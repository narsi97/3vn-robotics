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
`show: {kind: terminal}`: the lesson's own steps, in a terminal panel.

Nothing is invented. Each step's `run` becomes prompt lines and its
`expect` sits dimmed under it, so the panel can only say what the lesson
already says. Without JavaScript every step is visible; the script
(show/terminal.js) only adds Next and Back, and hides the steps after the
current one.
"""

KEYS = ('note',)
SCRIPT = 'show/terminal.js'


def _runnable(lesson):
    return [s for s in lesson.get('steps') or []
            if isinstance(s, dict) and str(s.get('run') or '').strip()]


def validate(spec, lesson, root):
    if len(_runnable(lesson)) < 2:
        return ['a terminal shows the lesson\'s steps, so it needs at least '
                'two steps with a `run`']
    return []


def caption(spec, lesson, root):
    return ('The commands are the lesson\'s. The text under them is what it '
            'says you should see, not a recording.')


def _prompt_lines(run, esc):
    """Prompt lines; a line after a trailing backslash continues, no prompt."""
    out, continued = [], False
    for line in str(run).strip().splitlines():
        ps = '' if continued else '<span class="term-ps" aria-hidden="true">$ </span>'
        out.append(f'<span class="term-line">{ps}{esc(line)}</span>')
        continued = line.rstrip().endswith('\\')
    return ''.join(out)


def render(spec, lesson, root, esc, inline):
    steps = _runnable(lesson)
    parts = []
    for n, step in enumerate(steps, 1):
        expect = str(step.get('expect') or '').strip()
        shown = (f'<div class="term-expect"><span class="vh">Expect: </span>'
                 f'{esc(expect)}</div>' if expect else '')
        parts.append(f'<div class="term-step" data-step="{n}">'
                     f'<div class="term-n">step {n} of {len(steps)}</div>'
                     f'<div class="term-run">{_prompt_lines(step["run"], esc)}</div>'
                     f'{shown}</div>')
    return ('<div class="term" data-term>'
            '<div class="term-bar" aria-hidden="true"><i></i><i></i><i></i></div>'
            '<div class="term-body" tabindex="0" role="region" '
            'aria-label="Terminal, the lesson\'s commands">'
            + ''.join(parts) + '</div></div>')


STYLE = """
.term { border: 1px solid var(--line); border-radius: 8px; background: var(--sunken);
  min-width: 0; max-width: 100%; overflow: hidden; }
.term-bar { display: flex; gap: 6px; padding: 8px 10px; background: var(--panel);
  border-bottom: 1px solid var(--line); }
.term-bar i { width: 9px; height: 9px; border-radius: 50%; background: var(--line); }
.term-body { padding: 10px 12px; overflow-x: auto; font-family: var(--mono);
  font-size: 13.5px; line-height: 1.5; color: var(--ink); }
.term-step + .term-step { margin-top: 12px; }
.term-step.now { }
.term-n { color: var(--dim); font-size: 12px; }
.term-line { display: block; white-space: pre; }
.term-ps { color: var(--accent); user-select: none; }
.term-expect { color: var(--dim); white-space: pre; margin-top: 2px; }
.term-ctl { display: flex; align-items: center; gap: 8px; padding: 8px 12px;
  border-top: 1px solid var(--line); background: var(--panel); font-size: 14px; }
.term-ctl button { font: inherit; color: var(--ink); background: var(--bg);
  border: 1px solid var(--line); border-radius: 6px; padding: 4px 12px;
  cursor: pointer; min-height: 32px; }
.term-ctl button:disabled { color: var(--dim); cursor: default; }
.term-ctl .term-pos { color: var(--dim); margin-left: auto; }
.term-step.now .term-n { color: var(--accent); }
"""
