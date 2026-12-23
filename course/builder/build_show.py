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
The picture a lesson carries: the `show:` field.

    show:
      kind: terminal

A lesson about tooling is not about the arm, so it should not be handed
the arm's simulation. `show:` names a picture that fits it instead. With
no `show:` nothing changes; `kind: robot` is the simulation, as before.
Any other kind replaces the lesson's inline simulation (its `lab:` tasks
stay on the Lab page).

Each kind other than `robot` is its own module, `show_<kind>.py`, and is
imported only when a lesson uses it. A kind that is named but not written
is therefore one clear error from `make course-check` ("kind X is not
built"), not an import crash that takes every lesson's check down with it.
A module provides:

    KEYS       the keys a `show:` of this kind may carry besides `kind`
    validate(spec, lesson, root) -> [errors]
    render(spec, lesson, root, esc, inline) -> html
    STYLE      its CSS, one string
    SCRIPT     optional, 'show/<kind>.js': a file under course/builder/ copied
               beside the pages and loaded as the page's module
    caption(spec, lesson, root) -> plain text   (optional)

The caption is the kind's one honest line about itself: where the picture
came from and what it is not. The framework puts it under the picture in
the same place for every kind. A module without `caption` must put its
own `<figcaption>` in what it renders; a picture with no line is a claim
nobody made out loud, so tests check the line is there.

Only the standard library and PyYAML, because the course check runs in a
bare python:3.12-alpine.
"""

import hashlib
import importlib
import pathlib

#: Every kind there is. `robot` is the simulation and needs no module.
KINDS = ('robot', 'pipeline', 'layers', 'terminal', 'graph')

#: The keys that name a file in the repository, whatever the kind. Checked
#: here once, so no kind has to remember to.
FILE_KEYS = ('workflow', 'dockerfile')
LIST_FILE_KEYS = ('change',)

#: Where those files may sit. These are the directories the site image
#: copies in (docker/Dockerfile.site), so a path elsewhere would pass
#: here and then be missing from the build.
FILE_ROOTS = ('.github/workflows/', 'docker/', 'src/')

_loaded = {}


def load_kind(kind):
    """Import show_<kind>, or return None when it has not been written."""
    if kind not in _loaded:
        try:
            _loaded[kind] = importlib.import_module(f'show_{kind}')
        except ModuleNotFoundError as err:
            if err.name != f'show_{kind}':
                raise  # the module exists and is broken: say so loudly
            _loaded[kind] = None
    return _loaded[kind]


def check_path(where, value, root, must_exist=True):
    """
    Problems with one repository path named by a `show:`.

    `must_exist` is for files a picture is drawn from (a workflow, a
    Dockerfile): the site image copies those, so they are there when the
    site is built. A path that only names something, like a layers lesson's
    `change`, need not be: the image does not carry docker/entrypoint.sh,
    and the kind checks such a path against its own source instead.
    """
    if not isinstance(value, str) or not value.strip():
        return [f'{where}: a file path is expected, not {value!r}']
    if value.startswith('/') or '..' in pathlib.PurePosixPath(value).parts:
        return [f'{where}: {value!r} must be a path inside the repository, '
                f'with no `..`']
    if not value.startswith(FILE_ROOTS):
        return [f'{where}: {value!r} must be under '
                + ', '.join(f'`{r}`' for r in FILE_ROOTS)
                + ', the directories the site image copies']
    if must_exist and not (root / value).exists():
        return [f'{where}: {value!r} does not exist']
    return []


def validate_show(where, lesson, root):
    """Every problem with a lesson's `show:`, as strings. [] when fine."""
    if 'show' not in lesson:
        return []
    spec = lesson['show']
    where = f'{where} show'
    if not isinstance(spec, dict):
        return [f'{where}: a mapping with a `kind`, not {type(spec).__name__}']
    kind = spec.get('kind')
    if kind not in KINDS:
        return [f'{where}: kind {kind!r} is not one of {", ".join(KINDS)}']
    if lesson.get('planned') and kind != 'robot':
        return [f'{where}: a planned lesson has no steps or files to draw '
                f'from, so it may carry only `kind: robot`']
    if kind == 'robot':
        extra = sorted(set(spec) - {'kind'})
        return [f'{where}: `robot` takes no keys, found {", ".join(extra)}'] if extra else []
    module = load_kind(kind)
    if module is None:
        return [f'{where}: kind {kind!r} is not built (course/builder/show_{kind}.py '
                f'is missing)']
    errors = []
    unknown = sorted(set(spec) - {'kind'} - set(module.KEYS))
    if unknown:
        errors.append(f'{where}: unknown key(s) {", ".join(unknown)}; '
                      f'{kind} takes {", ".join(module.KEYS) or "no keys"}')
    for key in FILE_KEYS:
        if key in spec:
            errors += check_path(f'{where} {key}', spec[key], root)
    for key in LIST_FILE_KEYS:
        if key in spec:
            paths = spec[key]
            if not isinstance(paths, list):
                errors.append(f'{where} {key}: a list of paths')
                continue
            for path in paths:
                errors += check_path(f'{where} {key}', path, root, must_exist=False)
    if errors:
        return errors  # the kind's own checks assume well-formed paths
    return [f'{where}: {e}' if not e.startswith(where) else e
            for e in module.validate(spec, lesson, root)]


def uses(lesson):
    """The kind a lesson shows, or None when it shows the simulation."""
    spec = lesson.get('show')
    kind = spec.get('kind') if isinstance(spec, dict) else None
    return kind if kind and kind != 'robot' else None


def render_show(lesson, root, esc, inline):
    """
    (html, style, script) for a lesson whose `show` is not `robot`.

    `script` is the kind's SCRIPT path, or None; the caller copies it and
    loads it. The same figure wraps every kind.
    """
    spec = lesson['show']
    kind = spec['kind']
    module = load_kind(kind)
    body = module.render(spec, lesson, root, esc, inline)
    caption = getattr(module, 'caption', None)
    line = (f'<figcaption class="show-line">{esc(caption(spec, lesson, root))}'
            f'</figcaption>' if caption else '')
    note = (f'<p class="show-note">{inline(spec["note"])}</p>'
            if spec.get('note') else '')
    html = f'{note}<figure class="show show-{kind}">{body}{line}</figure>'
    return html, SHOW_STYLE + module.STYLE, getattr(module, 'SCRIPT', None)


def script_version(scripts_dir, script):
    """A content hash for ?v=, so a changed script is a new URL."""
    return hashlib.sha1((scripts_dir / script).read_bytes()).hexdigest()[:10]


SHOW_STYLE = """
figure.show { margin: 16px 0; min-width: 0; }
figure.show > figcaption, .show-line { color: var(--dim); font-size: 13.5px;
  margin-top: 6px; }
.show-note { color: var(--dim); }
"""
