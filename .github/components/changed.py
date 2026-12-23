#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
Which components a change touches, and every component that uses one of
them: the CI jobs it needs (ADR-0007). Reads components.yaml.

    python3 .github/components/changed.py --base REV [--head REV]
    python3 .github/components/changed.py --all
    python3 .github/components/changed.py --files PATH...

Prints `components=["arm", "chess", ...]` (a JSON list) and appends the
same line to $GITHUB_OUTPUT when CI sets it. A job runs when
`contains(fromJSON(needs.changes.outputs.components), '<id>')`.

A component runs when a file it owns changed, when a file under one of its
`watches` changed, or when a component it `uses` runs. A change to a
component in `run_all_when` (the build itself: the Makefile, the workflows,
the images) runs every component. So does a file no component claims; the
boundary check fails on that one.

--base and --head are compared directly (git diff BASE HEAD). CI checks a
pull request out as its merge commit, whose first parent is the base
branch, so `--base HEAD^1` is exactly the pull request's change.
"""

import argparse
import json
import os
import pathlib
import subprocess
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import components  # noqa: E402


def changed_files(base, head):
    out = subprocess.run(['git', 'diff', '--name-only', '-z', base, head],
                         cwd=components.ROOT, capture_output=True, check=True).stdout
    return [p for p in out.decode('utf-8').split('\0') if p]


def needed(spec, files):
    """The component ids a change to `files` needs tested."""
    comps = spec['components']
    hit = set()
    for path in files:
        cid, _ = components.owner(spec, path)
        if cid is None or cid in spec.get('run_all_when', []):
            return set(comps)
        hit.add(cid)
        for other, comp in comps.items():
            if any(path.startswith(w) for w in comp['watches']):
                hit.add(other)
    return components.dependents(spec, hit)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[1])
    ap.add_argument('--base', help='the revision the change is measured from')
    ap.add_argument('--head', default='HEAD')
    ap.add_argument('--all', action='store_true', help='every component')
    ap.add_argument('--files', nargs='*', help='these paths instead of a diff')
    args = ap.parse_args(argv)
    spec = components.load()
    if args.all:
        ids = set(spec['components'])
    elif args.files is not None:
        ids = needed(spec, args.files)
    elif args.base:
        ids = needed(spec, changed_files(args.base, args.head))
    else:
        ap.error('--base, --files or --all')
    line = 'components=' + json.dumps(sorted(ids))
    print(line)
    if os.environ.get('GITHUB_OUTPUT'):
        with open(os.environ['GITHUB_OUTPUT'], 'a', encoding='utf-8') as out:
            out.write(line + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
