#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The boundary check (ADR-0007): one component reaches another only through
that component's interface, as components.yaml declares it.

    make boundary-check
    python3 .github/components/check_boundaries.py [--root DIR] [--list]

It fails, naming the file and line, on:

  * a file no component claims, or two claim equally;
  * two Python modules with one name (the host tools import each other by
    bare name, so a second `camera_host.py` would shadow the first);
  * an import from one component into another that is not in the other's
    interface: `import`, `from ... import`, `importlib.import_module('x')`
    and `__import__('x')`, and a path to another component's .py file in
    code (a module loaded by its path, a script run by it, or source
    read for a constant in it);
  * a test helper (`test_modules`) imported by anything but a test;
  * an import from a component the importer does not list under `uses`,
    which is what tells CI that a change to one must test the other;
  * a component with no README, or a path of one with no line in
    .github/CODEOWNERS;
  * a copy that has drifted from its source: the files under `copies` in
    components.yaml (the design tokens and the shell, which each screen
    that ships alone carries), and the text under `inline`.

--list prints every import across a boundary, then checks as usual.
Standard library and PyYAML only.
"""

import argparse
import ast
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import components  # noqa: E402

P = pathlib.PurePosixPath


def module_index(spec, files):
    """Every name the repository's code can be imported by.

    Returns ({top-level name: path}, {path: dotted name}, [problems]). A
    module is a .py file directly in one of `python_path` (the folders the
    host tools put on sys.path), or a package: a folder holding __init__.py
    that matches one of `packages` (the ROS packages' Python, the CAD
    library). The second map names every file by what an import would
    call it, packages' submodules included, so a load by path is checked
    like an import.
    """
    roots = {r.rstrip('/') for r in spec.get('python_path', [])}
    patterns = [P(p.rstrip('/')) for p in spec.get('packages', [])]
    index, by_path, problems = {}, {}, []

    def add(name, path):
        if name in index and index[name] != path:
            problems.append(f'{path}: a second module named {name!r} (the first is '
                            f'{index[name]}); module names must be unique')
            return
        index[name] = path

    def is_package(folder):
        return any(folder.match(str(p)) and len(folder.parts) == len(p.parts) for p in patterns)

    packages = sorted({P(f).parent for f in files
                       if P(f).name == '__init__.py' and is_package(P(f).parent)})
    for pkg in packages:
        add(pkg.name, str(pkg / '__init__.py'))
    for path in files:
        p = P(path)
        if p.suffix != '.py':
            continue
        if str(p.parent) in roots:
            add(p.stem, path)
            by_path[path] = p.stem
            continue
        for pkg in packages:
            if pkg in p.parents:
                parts = [pkg.name, *p.relative_to(pkg).with_suffix('').parts]
                if parts[-1] == '__init__':
                    parts.pop()
                by_path[path] = '.'.join(parts)
                break
    return index, by_path, problems


def _docstrings(tree):
    """The ids of every docstring node: text, not code."""
    out = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = node.body
            if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant) \
                    and isinstance(body[0].value.value, str):
                out.add(id(body[0].value))
    return out


def uses_in(source, by_path):
    """[(line, dotted name, how)] for everything one file imports, or loads by path."""
    tree = ast.parse(source)
    docs = _docstrings(tree)
    found = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                found.append((node.lineno, alias.name, 'import'))
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            for alias in node.names:
                found.append((node.lineno, f'{node.module}.{alias.name}', 'from'))
        elif isinstance(node, ast.Call):
            f = node.func
            dynamic = (isinstance(f, ast.Attribute) and f.attr == 'import_module') or \
                      (isinstance(f, ast.Name) and f.id == '__import__')
            if dynamic and node.args and isinstance(node.args[0], ast.Constant) \
                    and isinstance(node.args[0].value, str):
                found.append((node.lineno, node.args[0].value, 'import'))
        elif isinstance(node, ast.Constant) and isinstance(node.value, str) \
                and id(node) not in docs and node.value.endswith('.py') and '/' in node.value:
            name = by_path.get(node.value.lstrip('./'))
            if name:
                found.append((node.lineno, name, 'path'))
    return found


def resolve(name, how, index):
    """(the path it lives in, the dotted names an interface entry may match), or None.

    None is anything that is not this repository's: the standard library,
    PyYAML, rclpy.
    """
    top = name.split('.')[0]
    if top not in index:
        return None
    path = index[top]
    if path.endswith('__init__.py'):
        # A package: its interface names submodules. `from pkg.mod import x`
        # may name a function of pkg.mod, so pkg.mod counts as well.
        return path, [name] if how != 'from' else [name, name.rsplit('.', 1)[0]]
    return path, [top]   # a flat module: the module is the unit


def allowed(names, entries):
    """True if an interface entry is one of `names` or a package prefix of one."""
    return any(n == e or n.startswith(e + '.') for n in names for e in entries)


def is_test(path):
    name = P(path).name
    return name.startswith('test_') or name == 'conftest.py'


def codeowners_problems(spec, root):
    """Every component path needs a line of its own in .github/CODEOWNERS."""
    path = pathlib.Path(root) / '.github' / 'CODEOWNERS'
    if not path.is_file():
        return ['.github/CODEOWNERS: missing; it names who reviews each component']
    patterns = set()
    for line in path.read_text(encoding='utf-8').splitlines():
        line = line.strip()
        if line and not line.startswith('#'):
            patterns.add(line.split()[0].lstrip('/'))
    return [f'.github/CODEOWNERS: no line for {p} ({cid}); it keeps one section per '
            f'component, as components.yaml lists them'
            for cid, comp in spec['components'].items() for p in comp['paths']
            if p not in patterns]


def copy_problems(spec, root):
    """Every copy components.yaml lists still matches the file it is a copy of."""
    def read(path):
        path = pathlib.Path(root) / path
        return path.read_bytes() if path.is_file() else None

    out = []
    for source, places in spec.get('copies', {}).items():
        for path in places:
            if read(path) is None or read(path) != read(source):
                out.append(f'{path}: not the same as {source}, which it is a copy of. '
                           f'Change that one, then: cp {source} {path}')
    for source, places in spec.get('inline', {}).items():
        text = read(source)
        for path in places:
            if not text or text.strip() not in (read(path) or b''):
                out.append(f'{path}: does not hold the text of {source} as it is now')
    return out


def check(root, show=False):
    spec = components.load(root)
    files = components.tracked(root)
    comps = spec['components']
    problems = []

    owners = {}
    for path in files:
        cid, why = components.owner(spec, path)
        if cid is None:
            problems.append(f'{path}: {why} (components.yaml)')
        owners[path] = cid

    for cid, comp in comps.items():
        readme = comp.get('readme')
        if not readme or not (pathlib.Path(root) / readme).is_file():
            problems.append(f'components.yaml: {cid} has no README ({readme or "none named"})')
        for used in comp['uses']:
            if used not in comps:
                problems.append(f'components.yaml: {cid} uses {used!r}, which is not a component')
    problems += codeowners_problems(spec, root)
    problems += copy_problems(spec, root)

    index, by_path, dupes = module_index(spec, files)
    problems += dupes

    crossings = []
    for path in files:
        if not path.endswith('.py'):
            continue
        src = owners.get(path)
        try:
            found = uses_in((pathlib.Path(root) / path).read_text(encoding='utf-8'), by_path)
        except (SyntaxError, UnicodeDecodeError, FileNotFoundError) as e:
            problems.append(f'{path}: cannot be read as Python ({e.__class__.__name__})')
            continue
        for line, name, how in found:
            hit = resolve(name, how, index)
            if hit is None:
                continue
            dst, names = owners.get(hit[0]), hit[1]
            if dst is None or src is None or dst == src:
                continue
            iface = comps[dst]['interface']
            where = f'{path}:{line}'
            what = 'loads' if how == 'path' else 'imports'
            crossings.append(f'{where}: {src} {what} {names[0]} ({dst})')
            if allowed(names, iface['modules']):
                pass
            elif allowed(names, iface['test_modules']):
                if not is_test(path):
                    problems.append(f'{where}: {src} {what} {names[0]}, a test helper of {dst}, '
                                    f'outside a test')
            else:
                problems.append(f'{where}: {src} {what} {names[0]}, which is not in '
                                f"{dst}'s interface (components.yaml)")
            if dst not in comps[src]['uses']:
                problems.append(f'{where}: {src} {what} from {dst}, but components.yaml does '
                                f'not list {dst} under {src}: uses')

    if show:
        print('\n'.join(sorted(set(crossings))) or 'no imports cross a boundary')
        print()
    return sorted(set(problems))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[1])
    ap.add_argument('--root', default=str(components.ROOT))
    ap.add_argument('--list', action='store_true', help='print every crossing, then check')
    args = ap.parse_args(argv)
    problems = check(args.root, show=args.list)
    if problems:
        print('\n'.join(problems))
        print(f'\nboundary check: {len(problems)} problem(s). See components.yaml and '
              f'docs/decisions/0007-components.md.')
        return 1
    print('boundary check: every file has one component, every import across a '
          'boundary is in an interface, and every copy matches its source')
    return 0


if __name__ == '__main__':
    sys.exit(main())
