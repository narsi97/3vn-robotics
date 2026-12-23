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
The `graph` kind of a lesson's `show:`: a graph read from the repository,
never typed by hand, so the picture cannot drift from what it draws.

    show:
      kind: graph
      source: tf                     # the robot's frame tree
      focus: base_link               # optional: the frame highlighted first
      note: A sentence above the picture, in the lesson's words.

    show:
      kind: graph
      source: topics                 # nodes and topics, found in the source
      packages: [threevn_control]    # directories under src/
      focus: Teleop                  # optional: the node highlighted first

`tf`: links are nodes, joints are edges labelled with name and type. It is
the robot description the lab parses (build_lab.parse_urdf) plus what the
profile adds on top of upstream's file: the bench anchor and the overhead
camera's two frames. That description is fetched into vendor/, never
committed, so on a checkout without it (CI's course check) `validate` passes
and `render` says plainly that it was not fetched.

`topics`: every create_publisher, create_subscription, create_service,
create_client, ActionClient and ActionServer in the packages' Python source
whose topic is a string literal. A node is the class the call sits in, or the
file when it is at module level. A name built at run time cannot be read
from source, and is counted in the caption instead of guessed.

The picture is a layered top-down drawing computed here (no layout library:
the site build has only the standard library and PyYAML), as inline SVG with
the site's colour variables. The same facts are a plain list under it; the
SVG is aria-hidden. show/graph.js adds choose-to-highlight on top, reading
only what this file wrote.
"""

import ast
import json
import xml.etree.ElementTree as ET
from pathlib import Path

KEYS = ('source', 'packages', 'focus', 'note')
SCRIPT = 'show/graph.js'
SOURCES = ('tf', 'topics')

#: Directories whose Python is not the packages' own running code.
SKIP_DIRS = {'test', 'tests', '__pycache__', 'build', 'install', 'log'}

#: constructor name -> (relation of the caller, thing, type argument index,
#: name argument index, keyword for the type, keyword for the name).
#: `create_*` take (type, name, ...); the action classes take (node, type,
#: name, ...).
CALLS = {
    'create_publisher':     ('publishes', 'topic', 0, 1, 'msg_type', 'topic'),
    'create_subscription':  ('subscribes', 'topic', 0, 1, 'msg_type', 'topic'),
    'create_service':       ('serves', 'service', 0, 1, 'srv_type', 'srv_name'),
    'create_client':        ('calls', 'service', 0, 1, 'srv_type', 'srv_name'),
    'ActionClient':         ('acts', 'action', 1, 2, 'action_type', 'action_name'),
    'ActionServer':         ('serves', 'action', 1, 2, 'action_type', 'action_name'),
}

#: Whether the node is the source (True) or the target of the arrow.
#: A publisher feeds the topic; a subscriber is fed by it; a client asks the
#: service; a server answers it.
NODE_IS_SOURCE = {'create_publisher': True, 'create_subscription': False,
                  'create_service': False, 'create_client': True,
                  'ActionClient': True, 'ActionServer': False}

_VERB = {  # (relation, thing) -> how a node says it
    ('publishes', 'topic'): 'Publishes',
    ('subscribes', 'topic'): 'Subscribes to',
    ('calls', 'service'): 'Calls the service',
    ('serves', 'service'): 'Serves the service',
    ('acts', 'action'): 'Is a client of the action',
    ('serves', 'action'): 'Serves the action',
}
_BY = {  # (relation, thing) -> how a topic says who is on that end
    ('publishes', 'topic'): 'Published by',
    ('subscribes', 'topic'): 'Subscribed to by',
    ('calls', 'service'): 'Called by',
    ('serves', 'service'): 'Served by',
    ('acts', 'action'): 'Requested by',
    ('serves', 'action'): 'Served by',
}


# -- reading the sources ------------------------------------------------------

def _py_files(pkg_dir):
    for p in sorted(pkg_dir.rglob('*.py')):
        if not (set(p.relative_to(pkg_dir).parts[:-1]) & SKIP_DIRS):
            yield p


def _callee(func):
    if isinstance(func, ast.Attribute):
        return func.attr
    if isinstance(func, ast.Name):
        return func.id
    return None


def _arg(call, index, keyword):
    if len(call.args) > index:
        return call.args[index]
    for kw in call.keywords:
        if kw.arg == keyword:
            return kw.value
    return None


def scan_file(path, rel):
    """-> (found, unresolved, error). found = [(node label, callee, type,
    name)]; unresolved counts calls whose name is not a string literal."""
    try:
        tree = ast.parse(path.read_text(encoding='utf-8'))
    except (SyntaxError, UnicodeDecodeError, OSError) as e:
        return [], 0, f'{rel} cannot be read as Python: {type(e).__name__}'
    found, unresolved = [], 0
    stem = path.stem

    def walk(node, cls):
        nonlocal unresolved
        for child in ast.iter_child_nodes(node):
            if isinstance(child, ast.Call):
                callee = _callee(child.func)
                if callee in CALLS:
                    _, _, ti, ni, tk, nk = CALLS[callee]
                    name = _arg(child, ni, nk)
                    if isinstance(name, ast.Constant) and isinstance(name.value, str):
                        typ = _arg(child, ti, tk)
                        found.append((cls or stem, callee,
                                      ast.unparse(typ) if typ is not None else '?',
                                      name.value))
                    else:
                        unresolved += 1
            # The nearest enclosing class names the node; a nested class
            # inside a method is its own node.
            walk(child, child.name if isinstance(child, ast.ClassDef) else cls)
    walk(tree, None)
    return found, unresolved, None


def scan_packages(root, packages):
    """
    The graph of nodes and topics in src/<package>/.

    -> {'nodes': {id: label}, 'things': {id: {'kind','name','types'}},
        'edges': [(source id, target id, relation)], 'unresolved': int,
        'errors': [str]}. A node id is `package/file:Label` so two packages
    with a class of the same name stay two nodes.
    """
    nodes, things, edges, etype = {}, {}, [], {}
    unresolved, errors, seen = 0, [], set()
    for pkg in packages:
        for path in _py_files(Path(root) / 'src' / pkg):
            rel = path.relative_to(Path(root)).as_posix()
            found, un, err = scan_file(path, rel)
            unresolved += un
            if err:
                errors.append(err)
            for label, callee, typ, name in found:
                relation, thing = CALLS[callee][:2]
                nid = f'{pkg}/{path.stem}:{label}'
                tid = f'{thing}:{name}'
                nodes[nid] = label
                t = things.setdefault(tid, {'kind': thing, 'name': name,
                                            'types': []})
                if typ not in t['types']:
                    t['types'].append(typ)
                edge = ((nid, tid) if NODE_IS_SOURCE[callee] else (tid, nid)) \
                    + (relation,)
                if edge not in seen:
                    seen.add(edge)
                    edges.append(edge)
                    etype[edge] = typ
    return {'nodes': nodes, 'things': things, 'edges': edges,
            'etype': etype, 'unresolved': unresolved, 'errors': errors}


def load_tf(root):
    """
    The frame tree, or (None, why) when it cannot be drawn on this checkout.

    -> ({'links': [names], 'joints': [{name,type,parent,child}], 'roots'},
        None). Joins what build_lab.robot_model() joins -- upstream's URDF,
    the profile's bench anchor -- and the profile's `sensors.camera` frames
    (describe.py adds camera_link and camera_optical_frame, both fixed).
    Done here rather than by calling robot_model(), which also wants the
    profile's servos, poses and gripper and would make every fixture carry
    them.
    """
    import build_lab
    profile = build_lab.load_profile(root)
    if profile is None:
        return None, 'The robot profile is not in this checkout.'
    desc = profile.get('description') or {}
    urdf = Path(root) / build_lab.VENDOR / desc.get('urdf', '')
    if not desc.get('urdf') or not urdf.is_file():
        fetch = desc.get('fetch') or 'the fetch step in the repository README'
        return None, (f'The robot description ({build_lab.VENDOR}/'
                      f'{desc.get("urdf", "?")}) was not fetched in this '
                      f'build: it is downloaded, not stored in the '
                      f'repository, so there is no frame tree to draw here. '
                      f'Run `{fetch}` and rebuild.')
    links, joints = build_lab.parse_urdf(urdf.read_text(encoding='utf-8'))
    links = list(links)
    joints = [{k: j[k] for k in ('name', 'type', 'parent', 'child')}
              for j in joints]
    for j in joints:       # a joint may name a link the file never declares
        for end in (j['parent'], j['child']):
            if end not in links:
                links.append(end)
    anchor = desc.get('anchor')
    if anchor:
        if anchor['parent'] not in links:
            links.insert(0, anchor['parent'])
        joints.insert(0, {'name': f'{anchor["parent"]}_to_{anchor["child"]}',
                          'type': 'fixed', 'parent': anchor['parent'],
                          'child': anchor['child']})
    cam = (profile.get('sensors') or {}).get('camera')
    if cam and cam.get('parent'):
        for name, parent in (('camera_link', cam['parent']),
                             ('camera_optical_frame', 'camera_link')):
            links.append(name)
            joints.append({'name': f'{name}_joint', 'type': 'fixed',
                           'parent': parent, 'child': name})
    children = {j['child'] for j in joints}
    return {'links': links, 'joints': joints,
            'roots': [n for n in links if n not in children]}, None


# -- validate -----------------------------------------------------------------

def _package_errors(spec, root):
    pk = spec.get('packages')
    if not isinstance(pk, list) or not pk or \
            not all(isinstance(p, str) and p for p in pk):
        return ['`packages` is required for source topics: a list of '
                'directories under src/, such as [threevn_control].'], None
    errs = []
    for p in pk:
        if '/' in p or '\\' in p or p in ('.', '..'):
            errs.append(f'`packages` entry {p!r} must be a directory name '
                        'directly under src/.')
        elif not (Path(root) / 'src' / p).is_dir():
            errs.append(f'`packages` names src/{p}, which is not a '
                        'directory at this commit.')
    if len(set(pk)) != len(pk):
        errs.append('`packages` lists a package twice.')
    if errs:
        return errs, None
    g = scan_packages(root, pk)
    if g['errors']:
        return g['errors'], None
    if not g['edges']:
        return [f'No publisher, subscriber, service or action with a '
                f'literal name was found in {", ".join("src/" + p for p in pk)},'
                ' so there is nothing to draw.'], None
    return [], g


def validate(spec, lesson, root):
    where = f'Lesson {lesson.get("id", "?")}: '
    errs = []
    unknown = sorted(set(spec) - set(KEYS) - {'kind'})
    if unknown:
        errs.append(f'`show` has unknown keys {unknown} for kind graph; '
                    f'allowed: {list(KEYS)}.')
    source = spec.get('source')
    focus = spec.get('focus')
    if source not in SOURCES:
        errs.append(f'`source` is required and is one of {", ".join(SOURCES)}, '
                    f'not {source!r}.')
    elif source == 'tf':
        if 'packages' in spec:
            errs.append('`packages` belongs to source topics; source tf '
                        'draws the robot description.')
        if focus is not None:
            tf, _ = load_tf(root)   # missing description: nothing to check
            if tf is not None and focus not in tf['links']:
                errs.append(f'`focus` names the frame `{focus}`, which is not '
                            'in the robot description.')
    else:
        e, g = _package_errors(spec, root)
        errs += e
        if g is not None and focus is not None and \
                focus not in g['nodes'].values():
            errs.append(f'`focus` names `{focus}`, which is not a node found '
                        f'in those packages: {", ".join(sorted(set(g["nodes"].values())))}.')
    if focus is not None and not isinstance(focus, str):
        errs.append('`focus` must be a frame or node name.')
    note = spec.get('note')
    if note is not None and not isinstance(note, str):
        errs.append('`note` must be a sentence of text.')
    return [where + m for m in errs]


# -- layout -------------------------------------------------------------------

BOX_W, BOX_H, GAP_X, GAP_Y, PAD = 150, 28, 18, 62, 10
MAX_ROW = 6   # boxes in a row before it wraps: a wider drawing is too small
              # to read on a phone, and the list below says everything anyway


def layers(vertices, edges):
    """Layer per vertex, longest path from a source with back edges ignored.

    A node that both publishes and subscribes closes a loop; the drawing
    lays it out as if the loop's last arrow pointed up, and still draws it."""
    out = {v: [] for v in vertices}
    for a, b in edges:
        out[a].append(b)
    state, back = {}, set()

    def dfs(v):
        state[v] = 1
        for w in out[v]:
            if state.get(w) == 1:
                back.add((v, w))
            elif w not in state:
                dfs(w)
        state[v] = 2
    for v in vertices:
        if v not in state:
            dfs(v)
    inc = {v: [] for v in vertices}
    for a, b in edges:
        if (a, b) not in back and a != b:
            inc[b].append(a)
    memo = {}

    def lv(v):
        if v not in memo:
            memo[v] = 0 if not inc[v] else 1 + max(lv(a) for a in inc[v])
        return memo[v]
    return {v: lv(v) for v in vertices}


def layout(vertices, edges):
    """-> ({vertex: (x, y)} box centres, (width, height)). Rows are layers,
    split into several rows past MAX_ROW; within a row, vertices sit under the
    mean position of what feeds them so edges cross less."""
    layer = layers(vertices, edges)
    inc = {v: [] for v in vertices}
    for a, b in edges:
        inc[b].append(a)
    by_layer = {}
    for v in vertices:
        by_layer.setdefault(layer[v], []).append(v)
    pos, rows, y = {}, [], 0
    for li in sorted(by_layer):
        members = by_layer[li]
        if li:
            def key(v, members=members):
                xs = [pos[a][0] for a in inc[v] if a in pos]
                return sum(xs) / len(xs) if xs else 1e9
            members = sorted(members, key=key)
        for i in range(0, len(members), MAX_ROW):
            rows.append((y, members[i:i + MAX_ROW]))
            chunk = members[i:i + MAX_ROW]
            for k, v in enumerate(chunk):   # provisional, centred on 0
                pos[v] = ((k - (len(chunk) - 1) / 2) * (BOX_W + GAP_X), y)
            y += 1
    widest = max(len(r) for _, r in rows)
    width = widest * BOX_W + (widest - 1) * GAP_X + 2 * PAD
    out = {}
    for ri, (_, members) in enumerate(rows):
        total = len(members) * BOX_W + (len(members) - 1) * GAP_X
        x0 = (width - total) / 2
        for k, v in enumerate(members):
            out[v] = (x0 + k * (BOX_W + GAP_X) + BOX_W / 2,
                      PAD + ri * (BOX_H + GAP_Y) + BOX_H / 2)
    height = 2 * PAD + (len(rows) - 1) * (BOX_H + GAP_Y) + BOX_H
    return out, (width, height)


def _short(text, n, keep_tail=False):
    if len(text) <= n:
        return text
    return '…' + text[-(n - 1):] if keep_tail else text[:n - 1] + '…'


# -- facts, as the list says them and the picture is built from ---------------

def tf_model(tf):
    """-> (vertices [(id,label,kind)], edges [(a,b,label,cls)], facts
    {id: [lines]}). Both the picture and the list come from this."""
    parent_joint = {j['child']: j for j in tf['joints']}
    kids = {}
    for j in tf['joints']:
        kids.setdefault(j['parent'], []).append(j)
    facts = {}
    for name in tf['links']:
        lines = []
        pj = parent_joint.get(name)
        if pj:
            lines.append(f'Parent: {pj["parent"]}, through the {pj["type"]} '
                         f'joint {pj["name"]}.')
        else:
            lines.append('Root of the tree: no joint above it.')
        ch = kids.get(name, [])
        if ch:
            lines.append('Children: ' + '; '.join(
                f'{j["child"]} (joint {j["name"]}, {j["type"]})' for j in ch) + '.')
        else:
            lines.append('Children: none; this is the end of a chain.')
        facts[name] = lines
    vertices = [(n, n, 'link') for n in tf['links']]
    edges = [(j['parent'], j['child'], f'{j["name"]} ({j["type"]})',
              str(j['type'])) for j in tf['joints']]
    return vertices, edges, facts


def topics_model(g):
    nodes, things = g['nodes'], g['things']
    vertices = [(i, nodes[i], 'node') for i in sorted(nodes, key=lambda i: nodes[i])]
    vertices += [(i, things[i]['name'], things[i]['kind'])
                 for i in sorted(things, key=lambda i: things[i]['name'])]
    edges = [(a, b, rel, rel) for a, b, rel in g['edges']]
    facts = {i: [] for i, _, _ in vertices}
    for a, b, rel in g['edges']:
        node, thing = (a, b) if a in nodes else (b, a)
        t = things[thing]
        kind = t['kind']
        # The type this node wrote, not the topic's merged list: two types on
        # one name is the "never connect" bug, and the list shows it below.
        facts[node].append(f'{_VERB[(rel, kind)]} {t["name"]} '
                           f'({g["etype"][(a, b, rel)]}).')
        facts[thing].append(f'{_BY[(rel, kind)]} {nodes[node]}.')
    for i, _, _ in vertices:
        if i in things:
            ts = things[i]['types']
            kind = things[i]['kind']
            facts[i].insert(0, (f'{"An" if kind == "action" else "A"} {kind}, '
                                f'type {ts[0]}.') if len(ts) == 1 else
                            (f'{"An" if kind == "action" else "A"} {kind} '
                             f'written with different types: '
                             f'{", ".join(ts)}.'))
        elif not facts[i]:
            facts[i].append('Nothing found.')
    return vertices, edges, facts


# -- render -------------------------------------------------------------------

def _svg(vertices, edges, esc, a, focus_ids, tf):
    ids = [v[0] for v in vertices]
    pos, (w, h) = layout(ids, [(x, y) for x, y, _, _ in edges])
    out = [f'<svg class="gr-svg" viewBox="0 0 {w:.0f} {h:.0f}" '
           f'style="max-width:{w:.0f}px" aria-hidden="true" focusable="false">',
           '<defs><marker id="gr-arrow" viewBox="0 0 8 8" refX="7" refY="4" '
           'markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
           '<path d="M0 0 L8 4 L0 8 z" class="gr-head"/></marker></defs>']
    for x, y, label, cls in edges:
        (x1, y1), (x2, y2) = pos[x], pos[y]
        if y1 < y2:
            y1 += BOX_H / 2; y2 -= BOX_H / 2
        elif y1 > y2:
            y1 -= BOX_H / 2; y2 += BOX_H / 2
        else:
            x1 += BOX_W / 2 * (1 if x2 > x1 else -1)
            x2 -= BOX_W / 2 * (1 if x2 > x1 else -1)
        mid = (y1 + y2) / 2
        out.append(f'<path class="gr-edge gr-e-{a(cls)}" data-a="{a(x)}" '
                   f'data-b="{a(y)}" d="M{x1:.1f} {y1:.1f} C{x1:.1f} {mid:.1f} '
                   f'{x2:.1f} {mid:.1f} {x2:.1f} {y2:.1f}" '
                   'marker-end="url(#gr-arrow)"/>')
        if tf:
            out.append(f'<text class="gr-elabel" x="{(x1 + x2) / 2 + 6:.1f}" '
                       f'y="{mid + 3:.1f}">{esc(_short(label, 30))}</text>')
    for vid, label, kind in vertices:
        cx, cy = pos[vid]
        cls = f'gr-v gr-{kind}' + (' is-focus' if vid in focus_ids else '')
        text = _short(label, 21, keep_tail=kind in ('topic', 'service', 'action'))
        out.append(f'<g class="{cls}" data-id="{a(vid)}"><title>{esc(label)}'
                   f'</title><rect x="{cx - BOX_W / 2:.1f}" '
                   f'y="{cy - BOX_H / 2:.1f}" width="{BOX_W}" height="{BOX_H}" '
                   f'rx="{4 if kind in ("node", "link") else 14}"/>'
                   f'<text x="{cx:.1f}" y="{cy + 4:.1f}" text-anchor="middle">'
                   f'{esc(text)}</text></g>')
    out.append('</svg>')
    return '\n'.join(out)


def _list(vertices, facts, esc, a, focus_ids):
    out = []
    groups = [('link', 'Frames'), ('node', 'Nodes'), ('topic', 'Topics'),
              ('service', 'Services'), ('action', 'Actions')]
    for kind, title in groups:
        members = [v for v in vertices if v[2] == kind]
        if not members:
            continue
        out.append(f'<p class="gr-h">{title}</p><ul class="gr-list">')
        for vid, label, _ in members:
            cls = 'gr-item' + (' is-focus' if vid in focus_ids else '')
            out.append(f'<li class="{cls}" data-id="{a(vid)}">'
                       f'<span class="gr-name"><code>{esc(label)}</code></span>'
                       '<ul class="gr-facts">'
                       + ''.join(f'<li>{esc(t)}</li>' for t in facts[vid])
                       + '</ul></li>')
        out.append('</ul>')
    return '\n'.join(out)


def render(spec, lesson, root, esc, inline):
    def a(s):  # attribute-safe whatever `esc` leaves alone
        return esc(str(s)).replace('"', '&quot;')

    source, focus = spec['source'], spec.get('focus')
    if source == 'tf':
        tf, why = load_tf(root)
        if tf is None:
            return (f'<div data-show="graph" data-source="tf">'
                    f'<p class="gr-missing">{esc(why)}</p></div>')
        vertices, edges, facts = tf_model(tf)
        focus_ids = {focus} if focus else set()
        unit = 'frames, joined by joints'
    else:
        g = scan_packages(root, spec['packages'])
        if g['errors']:
            raise ValueError('; '.join(g['errors']))
        vertices, edges, facts = topics_model(g)
        focus_ids = {i for i, n in g['nodes'].items() if n == focus} if focus else set()
        unit = 'nodes, and the topics, services and actions between them'
    head = (f'<p class="gr-intro">{len(vertices)} {esc(unit)}. Choose one '
            'to highlight what it connects to.</p>')
    # A div, not a figure: build_show wraps every kind in the one figure and
    # adds the caption.
    return (f'<div data-show="graph" data-source="{a(source)}">{head}'
            f'<div class="gr-pic">{_svg(vertices, edges, esc, a, focus_ids, source == "tf")}</div>'
            f'<div class="gr-panel" role="status" aria-live="polite"></div>'
            f'{_list(vertices, facts, esc, a, focus_ids)}</div>')


def caption(spec, lesson, root):
    if spec.get('source') == 'tf':
        tf, _ = load_tf(root)
        if tf is None:
            return ('The frame tree is read from the robot description, which '
                    'is fetched and not part of this build, so none is drawn.')
        return ('Read from the robot description at this commit, plus the '
                "profile's bench anchor and overhead camera; not a live /tf, "
                'and joint axes and limits are not shown.')
    line = ('Found in the source by name; topics built at run time are not '
            'shown.')
    g = scan_packages(root, spec.get('packages') or [])
    if g['unresolved']:
        n = g['unresolved']
        line += (f' {n} call{"s" if n != 1 else ""} with a computed name '
                 f'{"were" if n != 1 else "was"} left out.')
    return line


STYLE = """
.show-graph { margin: 22px 0; max-width: 100%; }
.show-graph .gr-intro, .show-graph .gr-missing { color: var(--dim);
  margin: 0 0 8px; overflow-wrap: anywhere; }
.show-graph .gr-pic { overflow-x: auto; }
.show-graph .gr-svg { display: block; width: 100%; height: auto;
  margin: 0 auto; }
/* On a phone the graph scaled to the screen has labels too small to read.
   Keep it at a readable width and let it scroll sideways in its own box;
   the list under it has every fact either way. */
@media (max-width: 640px) {
  .show-graph .gr-svg { min-width: 600px; }
  .show-graph .gr-pic { border: 1px solid var(--line); border-radius: 10px;
    padding: 6px; -webkit-overflow-scrolling: touch; }
}
.show-graph .gr-edge { fill: none; stroke: var(--dim); stroke-width: 1.3;
  opacity: .8; }
.show-graph .gr-e-publishes, .show-graph .gr-e-subscribes { stroke: var(--accent); }
.show-graph .gr-e-calls, .show-graph .gr-e-serves { stroke: var(--teal); }
.show-graph .gr-e-acts { stroke: var(--violet); }
.show-graph .gr-e-revolute { stroke: var(--accent); }
.show-graph .gr-e-prismatic { stroke: var(--teal); }
.show-graph .gr-head { fill: var(--dim); }
.show-graph .gr-elabel { font-size: 9.5px; fill: var(--dim); stroke: var(--bg);
  stroke-width: 3px; paint-order: stroke; }
.show-graph .gr-v rect { fill: var(--panel); stroke: var(--line);
  stroke-width: 1.2; }
.show-graph .gr-v text { font-size: 11.5px; fill: var(--ink); }
.show-graph .gr-topic rect, .show-graph .gr-service rect,
.show-graph .gr-action rect { fill: var(--sunken); stroke: var(--accent); }
.show-graph .gr-v { cursor: pointer; }
.show-graph .gr-v.is-focus rect { stroke: var(--violet); stroke-width: 2.4; }
.show-graph.has-pick .gr-v, .show-graph.has-pick .gr-edge { opacity: .25; }
.show-graph.has-pick .gr-v.is-on, .show-graph.has-pick .gr-edge.is-on {
  opacity: 1; }
.show-graph.has-pick .gr-edge.is-on { stroke-width: 2.4; stroke: var(--violet); }
.show-graph.has-pick .gr-v.is-pick rect { stroke: var(--violet);
  stroke-width: 2.6; }
.show-graph .gr-panel { margin: 10px 0 0; min-height: 1.3em; color: var(--ink);
  font-size: .92rem; overflow-wrap: anywhere; }
.show-graph .gr-panel strong { color: var(--violet); }
.show-graph .gr-panel ul { margin: 4px 0 0; padding-left: 1.3em; }
.show-graph .gr-h { margin: 14px 0 4px; color: var(--violet); font-size: .78rem;
  text-transform: uppercase; letter-spacing: .06em; }
.show-graph .gr-list { list-style: none; margin: 0; padding: 0; }
.show-graph .gr-item { margin: 0 0 6px; padding: 6px 10px; min-width: 0;
  background: var(--panel); border: 1px solid var(--line);
  border-left: 3px solid var(--accent); border-radius: 6px; }
.show-graph .gr-item.is-focus { border-left-color: var(--violet); }
.show-graph .gr-item.is-pick { border-color: var(--violet); }
.show-graph .gr-name { font-weight: 600; overflow-wrap: anywhere; }
.show-graph .gr-facts { margin: 4px 0 0; padding-left: 1.3em; color: var(--dim);
  font-size: .88rem; overflow-wrap: anywhere; }
.show-graph button.gr-name { font: inherit; font-weight: 600; cursor: pointer;
  color: var(--ink); background: var(--sunken); border: 1px solid var(--line);
  border-radius: 5px; padding: 6px 10px; min-height: 34px; text-align: left;
  max-width: 100%; overflow-wrap: anywhere; }
.show-graph button.gr-name[aria-pressed="true"] { border-color: var(--violet);
  color: var(--violet); }
.show-graph button:focus-visible { outline: 2px solid var(--accent);
  outline-offset: 2px; }
"""
