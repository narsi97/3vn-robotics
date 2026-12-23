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
The `pipeline` kind of a lesson's `show:`: a GitHub Actions workflow drawn
from the workflow file itself, so the picture cannot drift from the file.

    show:
      kind: pipeline
      workflow: .github/workflows/ci.yml
      focus: build-and-test          # optional: the job opened first
      note: A sentence above the picture, in the lesson's words.

It draws what the file says: name, triggers, permissions, jobs in columns by
`needs:` depth, each job's steps. It does not run anything, and says so.
Without JavaScript it is a list of <details>; show/pipeline.js adds the
"Fail this job" model on top, from data- attributes written here.

Parsing needs PyYAML, which `make course-check` installs.
"""

import re
from html import escape as _html_escape
from pathlib import Path

import yaml

KEYS = ('workflow', 'focus', 'note')
SCRIPT = 'show/pipeline.js'

_WF_DIR = '.github/workflows/'


def _load(spec, root):
    """-> (workflow dict or None, [errors]). Shared by validate and render."""
    rel = spec.get('workflow')
    if not rel or not isinstance(rel, str):
        return None, ['`workflow` is required: the path of a file under '
                      '.github/workflows/.']
    if not rel.startswith(_WF_DIR) or '..' in Path(rel).parts:
        return None, [f'The workflow `{rel}` must be a path under '
                      f'{_WF_DIR}, which is the only place the site image '
                      'copies workflows from.']
    path = Path(root) / rel
    if not path.is_file():
        return None, [f'The workflow `{rel}` does not exist at this commit.']
    try:
        wf = yaml.safe_load(path.read_text(encoding='utf-8'))
    except yaml.YAMLError as e:
        return None, [f'The workflow `{rel}` is not valid YAML: '
                      f'{str(e).splitlines()[0] if str(e) else "parse error"}.']
    if not isinstance(wf, dict) or not isinstance(wf.get('jobs'), dict) \
            or not wf['jobs']:
        return None, [f'The workflow `{rel}` has no `jobs`, so there is '
                      'nothing to draw.']
    return wf, []


def _needs(job):
    n = job.get('needs') if isinstance(job, dict) else None
    if n is None:
        return []
    return [n] if isinstance(n, str) else [str(x) for x in n]


def _has_cycle(jobs):
    state = {}

    def visit(j):
        if state.get(j) == 1:
            return True
        if state.get(j) == 2:
            return False
        state[j] = 1
        for n in _needs(jobs[j]):
            if n in jobs and visit(n):
                return True
        state[j] = 2
        return False
    return any(visit(j) for j in jobs)


def validate(spec, lesson, root):
    where = f'Lesson {lesson.get("id", "?")}: '
    errs = []
    unknown = sorted(set(spec) - set(KEYS) - {'kind'})
    if unknown:
        errs.append(f'`show` has unknown keys {unknown} for kind pipeline; '
                    f'allowed: {list(KEYS)}.')
    wf, e = _load(spec, root)
    errs += e
    if wf is not None:
        jobs = wf['jobs']
        focus = spec.get('focus')
        if focus is not None and focus not in jobs:
            errs.append(f'`focus` names the job `{focus}`, but '
                        f'`{spec["workflow"]}` has only: '
                        f'{", ".join(jobs)}.')
        for jid, job in jobs.items():
            for n in _needs(job):
                if n not in jobs:
                    errs.append(f'The job `{jid}` in `{spec["workflow"]}` '
                                f'needs `{n}`, which is not a job in that '
                                'file.')
        if not errs and _has_cycle(jobs):
            errs.append(f'The jobs in `{spec["workflow"]}` need each other '
                        'in a loop, so they have no order to draw.')
    note = spec.get('note')
    if note is not None and not isinstance(note, str):
        errs.append('`note` must be a sentence of text.')
    return [where + m for m in errs]


# -- reading the workflow ---------------------------------------------------

def triggers(wf):
    """Event names, with branch filters when given.

    PyYAML (YAML 1.1) reads the bare key `on` as the boolean True, so look
    under both; a workflow written with `"on":` comes through as a string."""
    on = wf.get('on', wf.get(True))
    if on is None:
        return []
    if isinstance(on, str):
        return [on]
    if isinstance(on, list):
        return [str(x) for x in on]
    out = []
    for ev, cfg in on.items():
        br = cfg.get('branches') if isinstance(cfg, dict) else None
        out.append(f'{ev} ({", ".join(map(str, br))})' if br else str(ev))
    return out


def permissions(p):
    if p is None:
        return None
    if isinstance(p, str):
        return p
    return ', '.join(f'{k}: {v}' for k, v in p.items()) or 'none'


def _matrix_values(job):
    """{key: [values in order, unique]} from `matrix:` lists and `include:`."""
    m = ((job.get('strategy') or {}).get('matrix')) if isinstance(job, dict) \
        else None
    vals = {}
    if not isinstance(m, dict):
        return vals

    def add(k, v):
        if isinstance(v, (str, int, float, bool)):
            lst = vals.setdefault(k, [])
            if str(v) not in lst:
                lst.append(str(v))
    for k, v in m.items():
        if k in ('include', 'exclude'):
            continue
        for x in (v if isinstance(v, list) else [v]):
            add(k, x)
    for entry in m.get('include') or []:
        if isinstance(entry, dict):
            for k, v in entry.items():
                add(k, v)
    return vals


def display_name(jid, job):
    name = job.get('name') if isinstance(job, dict) else None
    if not name:
        return jid
    vals = _matrix_values(job)

    def sub(m):
        v = vals.get(m.group(1))
        return ', '.join(v) if v else m.group(0)
    return re.sub(r'\$\{\{\s*matrix\.([\w-]+)\s*\}\}', sub, str(name))


def step_label(step):
    if not isinstance(step, dict):
        return str(step)
    if step.get('name'):
        return str(step['name'])
    if step.get('uses'):
        # A pinned action's full 40-character commit wraps badly and tells a
        # reader nothing more than its first 7; the step's own file has it all.
        action, _, ref = str(step['uses']).partition('@')
        if len(ref) == 40 and all(c in '0123456789abcdef' for c in ref):
            ref = ref[:7]
        return f'{action}@{ref}' if ref else action
    run = str(step.get('run') or '').strip()
    return run.splitlines()[0] if run else '(empty step)'


def levels(jobs):
    """job id -> column, 0 for jobs with no `needs`, else 1 + deepest need."""
    memo = {}

    def lv(j, seen=()):
        if j in memo:
            return memo[j]
        ns = [n for n in _needs(jobs[j]) if n in jobs and n not in seen]
        memo[j] = 0 if not ns else 1 + max(lv(n, seen + (j,)) for n in ns)
        return memo[j]
    return {j: lv(j) for j in jobs}


def runs_anyway(job):
    cond = str(job.get('if') or '') if isinstance(job, dict) else ''
    return 'always()' in cond or 'failure()' in cond


def statuses(jobs, failed):
    """Model of `needs:` after the jobs in `failed` fail. pipeline.js does the
    same sum; this copy is what the tests hold it to.

    A job whose need failed or was skipped is skipped, unless its `if:` has
    always() or failure(), in which case it runs anyway -- and what needs it
    then runs as usual, because it ran."""
    memo = {}

    def st(j):
        if j in memo:
            return memo[j]
        if j in failed:
            memo[j] = 'failed'
        elif any(st(n) in ('failed', 'skipped') for n in _needs(jobs[j])
                 if n in jobs):
            memo[j] = 'anyway' if runs_anyway(jobs[j]) else 'skipped'
        else:
            memo[j] = 'ok'
        return memo[j]
    return {j: st(j) for j in jobs}


# -- drawing -----------------------------------------------------------------

def render(spec, lesson, root, esc, inline):
    wf, errs = _load(spec, root)
    if wf is None:
        raise ValueError('; '.join(errs))
    jobs = wf['jobs']
    focus = spec.get('focus')
    lv = levels(jobs)

    def a(s):  # attribute-safe whatever `esc` leaves alone
        return esc(str(s)).replace('"', '&quot;')

    # A div, not a figure: build_show.render_show wraps every kind in the
    # one <figure class="show show-pipeline"> and adds its caption.
    out = ['<div data-show="pipeline">']
    head = f'<p class="pl-name">{esc(str(wf.get("name") or spec["workflow"]))}</p>'
    trig = triggers(wf)
    meta = []
    if trig:
        meta.append('<span class="pl-k">runs on</span> ' + ', '.join(
            f'<code>{esc(t)}</code>' for t in trig))
    wp = permissions(wf.get('permissions'))
    if wp is not None:
        meta.append(f'<span class="pl-k">permissions</span> <code>{esc(wp)}</code>')
    out.append(f'<div class="pl-head">{head}'
               + ''.join(f'<p class="pl-meta">{m}</p>' for m in meta) + '</div>')

    out.append('<div class="pl-cols">')
    for col in range(max(lv.values()) + 1):
        out.append('<ol class="pl-col">')
        for jid, job in jobs.items():
            if lv[jid] != col:
                continue
            job = job if isinstance(job, dict) else {}
            ns = _needs(job)
            cls = 'pl-job' + (' is-focus' if jid == focus else '')
            attrs = (f'class="{cls}" data-job="{a(jid)}" '
                     f'data-needs="{a(" ".join(ns))}"')
            if runs_anyway(job):
                attrs += ' data-anyway="1"'
            op = ' open' if jid == focus else ''
            out.append(f'<li {attrs}><details{op}>'
                       f'<summary><span class="pl-title">'
                       f'{esc(display_name(jid, job))}</span>'
                       '<span class="pl-state"></span></summary>')
            if ns:
                out.append('<p class="pl-needs">needs: '
                           + ', '.join(f'<code>{esc(n)}</code>' for n in ns)
                           + '</p>')
            jp = permissions(job.get('permissions'))
            if jp is not None:
                out.append('<p class="pl-needs"><span class="pl-k">permissions'
                           f'</span> <code>{esc(jp)}</code></p>')
            if job.get('if'):
                out.append('<p class="pl-needs"><span class="pl-k">if</span> '
                           f'<code>{esc(str(job["if"]))}</code></p>')
            steps = job.get('steps') or []
            if steps:
                out.append('<ol class="pl-steps">' + ''.join(
                    f'<li>{esc(step_label(s))}</li>' for s in steps) + '</ol>')
            else:
                out.append('<p class="pl-needs">No steps listed '
                           '(a reusable workflow call).</p>')
            out.append('</details></li>')
        out.append('</ol>')
    out.append('</div>')
    out.append('</div>')
    return '\n'.join(out)


def caption(spec, lesson, root):
    return (f'Drawn from {spec["workflow"]} at this commit. How GitHub runs '
            'needs:, modelled; not a run.')


STYLE = """
.show-pipeline { margin: 22px 0; max-width: 100%; }
.show-pipeline .pl-head { margin-bottom: 10px; }
.show-pipeline .pl-name { font-family: var(--serif); font-size: 1.15rem;
  font-weight: 600; margin: 0 0 4px; color: var(--ink); }
.show-pipeline .pl-meta { margin: 2px 0; color: var(--dim); font-size: .9rem;
  overflow-wrap: anywhere; }
.show-pipeline .pl-k { color: var(--violet); font-size: .78rem;
  text-transform: uppercase; letter-spacing: .06em; }
.show-pipeline .pl-cols { display: flex; gap: 14px; align-items: flex-start;
  overflow-x: auto; padding-bottom: 4px; }
.show-pipeline .pl-col { list-style: none; margin: 0; padding: 0;
  display: flex; flex-direction: column; gap: 10px; flex: 1 1 0;
  min-width: 190px; }
.show-pipeline .pl-job { background: var(--panel); border: 1px solid var(--line);
  border-left: 3px solid var(--accent); border-radius: 6px; padding: 8px 10px;
  min-width: 0; }
.show-pipeline .pl-job.is-focus { border-left-color: var(--violet); }
.show-pipeline summary { cursor: pointer; display: flex; gap: 8px;
  justify-content: space-between; align-items: baseline; color: var(--ink);
  font-weight: 600; overflow-wrap: anywhere; }
.show-pipeline summary:focus-visible, .show-pipeline button:focus-visible {
  outline: 2px solid var(--accent); outline-offset: 2px; }
.show-pipeline .pl-needs { margin: 6px 0 0; color: var(--dim);
  font-size: .85rem; overflow-wrap: anywhere; }
.show-pipeline .pl-steps { margin: 8px 0 0; padding-left: 1.4em;
  font-size: .88rem; color: var(--ink); }
.show-pipeline .pl-steps li { margin: 2px 0; overflow-wrap: anywhere; }
.show-pipeline .pl-state { font-size: .75rem; font-weight: 600;
  white-space: nowrap; }
.show-pipeline .pl-job[data-state="failed"] { border-left-color: var(--bad);
  background: var(--sunken); }
.show-pipeline .pl-job[data-state="failed"] .pl-state { color: var(--bad); }
.show-pipeline .pl-job[data-state="skipped"] { border-left-color: var(--line);
  opacity: .6; background: var(--sunken); }
.show-pipeline .pl-job[data-state="skipped"] summary { text-decoration:
  line-through; color: var(--dim); }
.show-pipeline .pl-job[data-state="skipped"] .pl-state { color: var(--dim); }
.show-pipeline .pl-job[data-state="anyway"] { border-left-color: var(--warn); }
.show-pipeline .pl-job[data-state="anyway"] .pl-state { color: var(--warn); }
.show-pipeline .pl-tools { margin: 8px 0 0; display: flex; gap: 8px;
  flex-wrap: wrap; align-items: center; }
.show-pipeline button { font: inherit; font-size: .85rem; cursor: pointer;
  color: var(--ink); background: var(--sunken); border: 1px solid var(--line);
  border-radius: 5px; padding: 6px 10px; min-height: 34px; }
.show-pipeline button[aria-pressed="true"] { border-color: var(--bad);
  color: var(--bad); }
.show-pipeline .pl-status { color: var(--dim); font-size: .88rem;
  margin: 8px 0 0; min-height: 1.3em; }
@media (max-width: 640px) {
  .show-pipeline .pl-cols { flex-direction: column; overflow-x: visible;
    gap: 10px; }
  .show-pipeline .pl-col { min-width: 0; width: 100%; flex: none; }
}
"""
