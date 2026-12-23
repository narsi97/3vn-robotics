# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
What the components are, read from components.yaml (ADR-0007).

Shared by check_boundaries.py (the boundary check) and changed.py (which CI
jobs a change needs). Standard library and PyYAML only: the check runs on a
bare CI runner as well as on the host.
"""

import fnmatch
import os
import pathlib
import subprocess

import yaml

ROOT = pathlib.Path(__file__).resolve().parents[2]
SPEC = 'components.yaml'

#: Never anyone's: made by a build, a fetch or a virtualenv, and gitignored.
#: Only the walk without git needs this; git does not list them.
GENERATED = ('.git', 'build', 'install', 'log', 'site', 'vendor', '__pycache__',
             '.venv-host', '.venv-policy', '.pytest_cache', '.local', 'node_modules')


def load(root=ROOT):
    """components.yaml, with each component's id in its own entry."""
    spec = yaml.safe_load((pathlib.Path(root) / SPEC).read_text(encoding='utf-8'))
    for cid, comp in spec['components'].items():
        comp['id'] = cid
        comp.setdefault('uses', [])
        comp.setdefault('watches', [])
        comp.setdefault('interface', {})
        comp['interface'].setdefault('modules', [])
        comp['interface'].setdefault('test_modules', [])
    return spec


def tracked(root=ROOT):
    """Every file git tracks (staged included), as posix paths from the root.

    Without git (a source tarball, a container with no .git) it walks the
    folder instead, leaving out what GENERATED names.
    """
    root = pathlib.Path(root)
    try:
        out = subprocess.run(['git', 'ls-files', '-z'], cwd=root, capture_output=True,
                             check=True, timeout=60).stdout
        return sorted(p for p in out.decode('utf-8').split('\0') if p)
    except (OSError, subprocess.SubprocessError):
        found = []
        for here, dirs, files in os.walk(root):
            dirs[:] = [d for d in dirs if d not in GENERATED]
            rel = pathlib.Path(here).relative_to(root)
            found += [(rel / f).as_posix() if str(rel) != '.' else f for f in files]
        return sorted(found)


def _match(pattern, path):
    """How specifically `pattern` claims `path`: its length, or 0 if it does not."""
    if pattern.endswith('/'):
        return len(pattern) if path.startswith(pattern) else 0
    if any(ch in pattern for ch in '*?['):
        return len(pattern) if fnmatch.fnmatchcase(path, pattern) else 0
    return len(pattern) + 1 if path == pattern else 0


def owner(spec, path):
    """(component id, None) for the most specific claim; (None, why) otherwise."""
    best, who = 0, []
    for cid, comp in spec['components'].items():
        for pattern in comp['paths']:
            n = _match(pattern, path)
            if n > best:
                best, who = n, [cid]
            elif n and n == best and cid not in who:
                who.append(cid)
    if not who:
        return None, 'no component claims it'
    if len(who) > 1:
        return None, f'claimed equally by {", ".join(who)}'
    return who[0], None


def dependents(spec, changed):
    """`changed` (component ids) and every component that uses one, at any depth."""
    users = {cid: set() for cid in spec['components']}
    for cid, comp in spec['components'].items():
        for used in comp['uses']:
            users.setdefault(used, set()).add(cid)
    out, todo = set(changed), list(changed)
    while todo:
        for user in users.get(todo.pop(), ()):
            if user not in out:
                out.add(user)
                todo.append(user)
    return out
