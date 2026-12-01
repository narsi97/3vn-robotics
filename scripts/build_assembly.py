#!/usr/bin/env python3
"""
Wiring and assembly guides, from course/assembly/<profile>.yaml.

One data file per robot: its parts, their connectors, the wires between
them and the steps that put it together. This module checks that file and
draws the pages from it: the parts list, a wiring diagram and one page per
step. Nothing here knows about the SO-101; another robot is another file.

The checks are the point. A learner follows these pages with a soldering
iron's worth of trust and a few hundred dollars of parts on the bench, so
the build refuses what would hurt them: parts that do not add up, a wire
into a connector that is already full, a servo chain with a gap or two
servos on one id, a supply a part cannot take, and any instruction for a
step that depends on a question nobody has answered yet. Such a step is
published "on hold", with the question and nothing to follow.

The diagram shows what connects to what. It is not an electrical
simulation, and the pages say so.
"""

import datetime
import html as htmllib
import pathlib

FOLDER = 'course/assembly'

#: Part kinds, in the order the parts list shows them, with their heading.
KINDS = (('printed', 'Printed parts'), ('servo', 'Servos'), ('fastener', 'Screws'),
         ('electronic', 'Electronics'), ('cable', 'Cables'), ('tool', 'Tools'))
PORT_KINDS = ('power', 'data', 'bus', 'signal')
GROUPS = (('prepare', 'Prepare'), ('assemble', 'Assemble'), ('wire', 'Wire'),
          ('calibrate', 'Calibrate'))
VERIFIED = ('documented', 'built')
#: The keys each entry may have. Anything else is refused: a typo is
#: otherwise ignored, and so is half of an unquoted `name: A driver, size 0`
#: inside braces, which YAML reads as a name and a second, empty key.
TOP_KEYS = ('robot', 'title', 'summary', 'sources', 'questions', 'controller', 'parts',
            'connections', 'steps')
PART_KEYS = ('id', 'kind', 'name', 'qty', 'file', 'model', 'notes', 'ports', 'supplied',
             'bus_id', 'joint')
PORT_KEYS = ('id', 'kind', 'volts', 'accepts', 'question')
CONNECTION_KEYS = ('id', 'from', 'to', 'cable')
STEP_KEYS = ('id', 'group', 'title', 'summary', 'do', 'check', 'warnings', 'unclear',
             'uses', 'tools', 'connects', 'sets_ids', 'fits', 'needs_power', 'hold',
             'source', 'verified', 'built')
UNRESOLVED = 'unresolved'
#: Keys a step on hold may not carry: anything a learner could follow.
FOLLOWABLE = ('do', 'check', 'warnings', 'unclear')


def esc(text):
    return htmllib.escape(str(text), quote=True)


def load(root, profile_name):
    """The robot's assembly data, or None when it has none."""
    import yaml
    path = pathlib.Path(root) / FOLDER / f'{profile_name}.yaml'
    if not path.is_file():
        return None
    return yaml.safe_load(path.read_text())


# ------------------------------------------------------------------ check

def _number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _range(value):
    return (isinstance(value, list) and len(value) == 2
            and all(_number(v) for v in value) and value[0] <= value[1])


def _dupes(items):
    seen, twice = set(), []
    for item in items:
        if item in seen and item not in twice:
            twice.append(item)
        seen.add(item)
    return twice


def validate(data, profile=None):
    """Every problem with an assembly file, as a list of sentences."""
    if not isinstance(data, dict):
        return ['assembly: the file is not a mapping']
    errors = []
    say = errors.append
    for key in ('robot', 'title', 'summary', 'sources', 'controller', 'parts',
                'connections', 'steps'):
        if not data.get(key):
            say(f'assembly: `{key}` is missing')
    if errors:
        return errors

    def known(where, entry, allowed):
        for key in entry:
            if key not in allowed:
                say(f'{where}: unknown key {key!r} (is a value with a comma unquoted?)')

    known('assembly', data, TOP_KEYS)
    questions = data.get('questions') or {}
    sources = data['sources']
    used_questions = set()
    for qid, q in questions.items():
        for key in ('title', 'detail', 'settled_by'):
            if not (isinstance(q, dict) and q.get(key)):
                say(f'assembly: question {qid!r} needs `{key}`')

    def question(where, qid):
        used_questions.add(qid)
        if qid not in questions:
            say(f'{where}: question {qid!r} is not in `questions`')

    # ---- parts and their ports
    parts, ports = {}, {}
    for twice in _dupes(p.get('id') for p in data['parts']):
        say(f'assembly: two parts are called {twice!r}')
    kinds = [k for k, _ in KINDS]
    for part in data['parts']:
        pid = part.get('id')
        where = f'part {pid}'
        if not pid or not part.get('name'):
            say(f'{where}: needs `id` and `name`')
            continue
        parts[pid] = part
        known(where, part, PART_KEYS)
        if part.get('kind') not in kinds:
            say(f'{where}: kind {part.get("kind")!r} is not one of {", ".join(kinds)}')
        if part.get('kind') != 'tool' and not (isinstance(part.get('qty'), int)
                                               and part['qty'] > 0):
            say(f'{where}: needs a whole `qty` above 0')
        if part.get('kind') == 'servo' and part.get('qty') != 1:
            say(f'{where}: each servo is its own part with qty 1, so each has its own place')
        for twice in _dupes(p.get('id') for p in part.get('ports') or []):
            say(f'{where}: two ports are called {twice!r}')
        for port in part.get('ports') or []:
            ref = f'{pid}.{port.get("id")}'
            ports[ref] = port
            known(f'port {ref}', port, PORT_KEYS)
            if port.get('kind') not in PORT_KINDS:
                say(f'port {ref}: kind is one of {", ".join(PORT_KINDS)}')
            for key, good, shape in (('volts', _number, 'a number'),
                                     ('accepts', _range, '[lowest, highest]')):
                if key in port and port[key] != UNRESOLVED and not good(port[key]):
                    say(f'port {ref}: `{key}` is {shape}, or {UNRESOLVED!r}')
                if port.get(key) == UNRESOLVED:
                    question(f'port {ref}', port.get('question'))

    if data['controller'] not in parts:
        say(f'assembly: controller {data["controller"]!r} is not a part')

    # ---- connections
    connections, filled = {}, {}
    for twice in _dupes(c.get('id') for c in data['connections']):
        say(f'assembly: two connections are called {twice!r}')
    cable_use = {}
    for conn in data['connections']:
        cid = conn.get('id')
        where = f'connection {cid}'
        known(where, conn, CONNECTION_KEYS)
        ends = []
        for side in ('from', 'to'):
            ref = conn.get(side)
            if ref not in ports:
                say(f'{where}: `{side}` {ref!r} is not a port of any part')
                continue
            if ref in filled:
                say(f'{where}: port {ref} already holds connection {filled[ref]}')
            filled[ref] = cid
            ends.append(ports[ref])
        cable = conn.get('cable')
        if cable not in parts or parts[cable].get('kind') != 'cable':
            say(f'{where}: `cable` {cable!r} is not a cable in the parts')
        else:
            cable_use[cable] = cable_use.get(cable, 0) + 1
        if len(ends) == 2:
            if ends[0].get('kind') != ends[1].get('kind'):
                say(f'{where}: joins a {ends[0].get("kind")} port to a '
                    f'{ends[1].get("kind")} port')
            elif ends[0].get('kind') == 'power':
                if 'volts' not in ends[0]:
                    say(f'{where}: the power source {conn["from"]} states no `volts`')
                if 'accepts' not in ends[1]:
                    say(f'{where}: the power input {conn["to"]} states no `accepts`')
                volts, accepts = ends[0].get('volts'), ends[1].get('accepts')
                if _number(volts) and _range(accepts) and not accepts[0] <= volts <= accepts[1]:
                    say(f'{where}: {conn["from"]} gives {volts} V but {conn["to"]} '
                        f'takes {accepts[0]} to {accepts[1]} V')
            connections[cid] = conn
    for pid, part in parts.items():
        if part.get('kind') == 'cable' and cable_use.get(pid, 0) != part.get('qty'):
            say(f'part {pid}: qty {part.get("qty")} but {cable_use.get(pid, 0)} '
                f'connections use it')

    errors.extend(_check_servos(data, parts, ports, connections, profile))

    # ---- steps
    steps = data['steps']
    for twice in _dupes(s.get('id') for s in steps):
        say(f'assembly: two steps are called {twice!r}')
    used, made, fitted, ids_set = {}, {}, {}, set()
    power_open = any(
        UNRESOLVED in (ports.get(c['from'], {}).get('volts'),
                       ports.get(c['to'], {}).get('accepts'))
        for c in connections.values())
    groups = [g for g, _ in GROUPS]
    for step in steps:
        sid = step.get('id')
        where = f'step {sid}'
        known(where, step, STEP_KEYS)
        for key in ('id', 'title', 'summary', 'group', 'source', 'verified'):
            if not step.get(key):
                say(f'{where}: needs `{key}`')
        if step.get('group') not in groups:
            say(f'{where}: group is one of {", ".join(groups)}')
        if step.get('source') not in sources:
            say(f'{where}: source {step.get("source")!r} is not in `sources`')
        if step.get('verified') not in VERIFIED:
            say(f'{where}: verified is one of {", ".join(VERIFIED)}')
        built = step.get('built')
        if step.get('verified') == 'built' and not (
                isinstance(built, dict) and built.get('note')
                and isinstance(built.get('date'), datetime.date)):
            say(f'{where}: `verified: built` needs `built:` with a `date` and a `note` '
                f'from whoever built it')
        for pid, qty in (step.get('uses') or {}).items():
            if pid not in parts:
                say(f'{where}: uses {pid!r}, which is not a part')
            elif parts[pid].get('kind') == 'tool':
                say(f'{where}: {pid} is a tool; list it under `tools`')
            if not (isinstance(qty, int) and qty > 0):
                say(f'{where}: uses {pid}: the quantity is a whole number above 0')
            else:
                used[pid] = used.get(pid, 0) + qty
        for tool in step.get('tools') or []:
            if parts.get(tool, {}).get('kind') != 'tool':
                say(f'{where}: tool {tool!r} is not a tool in the parts')
        makes_power = False
        for cid in step.get('connects') or []:
            if cid not in connections:
                say(f'{where}: connects {cid!r}, which is not a connection')
                continue
            if cid in made:
                say(f'{where}: connection {cid} is already made in step {made[cid]}')
            made[cid] = sid
            if ports.get(connections[cid]['from'], {}).get('kind') == 'power':
                makes_power = True
        for servo in step.get('sets_ids') or []:
            if parts.get(servo, {}).get('kind') != 'servo':
                say(f'{where}: sets the id of {servo!r}, which is not a servo')
            ids_set.add(servo)
        for servo in step.get('fits') or []:
            if parts.get(servo, {}).get('kind') != 'servo':
                say(f'{where}: fits {servo!r}, which is not a servo')
                continue
            if servo in fitted:
                say(f'{where}: {servo} is already fitted in step {fitted[servo]}')
            fitted[servo] = sid
            if parts[servo].get('bus_id') is not None and servo not in ids_set:
                say(f'{where}: fits {servo} before any step sets its id')
        hold = step.get('hold')
        if hold:
            question(where, hold)
            extra = [k for k in FOLLOWABLE if step.get(k)]
            if extra:
                say(f'{where}: is on hold, so it may not carry {", ".join(extra)}: a step '
                    f'nobody may follow has nothing to follow')
        else:
            # Derived from the wiring too, so forgetting the flag is not a way
            # round the hold.
            if power_open and (step.get('needs_power') or makes_power):
                say(f'{where}: needs power while the voltage is unresolved, so it must '
                    f'`hold` on that question')
            if not step.get('do') or not step.get('check'):
                say(f'{where}: needs `do` and `check`')

    for cid in connections:
        if cid not in made:
            say(f'connection {cid}: no step makes it')
    for pid, part in parts.items():
        if part.get('kind') == 'tool':
            continue
        if used.get(pid, 0) != part.get('qty'):
            say(f'part {pid}: the list says {part.get("qty")} but the steps use '
                f'{used.get(pid, 0)}')
        if part.get('kind') == 'servo' and pid not in fitted:
            say(f'part {pid}: no step fits this servo')
    for qid in questions:
        if qid not in used_questions:
            say(f'assembly: question {qid!r} is not used by any port or step')
    return errors


def _check_servos(data, parts, ports, connections, profile):
    """The servo wiring: ids, the robot's profile, and every servo reached."""
    errors = []
    say = errors.append
    controller = data['controller']
    servos = {pid: p for pid, p in parts.items() if p.get('kind') == 'servo'}

    for twice in _dupes(p['bus_id'] for p in servos.values() if p.get('bus_id') is not None):
        say(f'servos: two servos have bus id {twice}')
    for pid, part in servos.items():
        kinds = {p.get('kind') for p in part.get('ports') or []}
        if 'bus' in kinds and part.get('bus_id') is None:
            say(f'servo {pid}: is on a bus, so it needs a `bus_id`')
        joint = part.get('joint')
        if profile is not None and joint:
            spec = (profile.get('joints') or {}).get(joint)
            if not spec:
                say(f'servo {pid}: the robot profile has no joint {joint!r}')
            elif spec.get('id') != part.get('bus_id'):
                say(f'servo {pid}: bus id {part.get("bus_id")} but the profile gives '
                    f'{joint} id {spec.get("id")}')

    # A bus is one unbroken line from the controller through its servos.
    neighbours = {}
    for conn in connections.values():
        if ports[conn['from']].get('kind') == 'bus':
            a, b = conn['from'].split('.')[0], conn['to'].split('.')[0]
            neighbours.setdefault(a, []).append(b)
            neighbours.setdefault(b, []).append(a)
    on_bus = {pid for pid, p in servos.items()
              if any(q.get('kind') == 'bus' for q in p.get('ports') or [])}
    if on_bus:
        if len(neighbours.get(controller, [])) != 1:
            say('servos: exactly one bus cable leaves the controller')
        branched = [n for n, near in neighbours.items() if len(near) > 2]
        if branched:
            say(f'servos: the bus branches at {", ".join(branched)}; it is one chain')
        reached, todo = set(), [controller]
        while todo:
            node = todo.pop()
            if node not in reached:
                reached.add(node)
                todo.extend(neighbours.get(node, []))
        for pid in sorted(on_bus - reached):
            say(f'servos: the chain from {controller} does not reach {pid}')
        links = sum(len(v) for v in neighbours.values()) // 2
        if not branched and not on_bus - reached and links >= len(neighbours):
            say('servos: the bus loops back on itself')

    # A servo with its own signal wire runs straight to the controller.
    for pid, part in servos.items():
        if pid in on_bus:
            continue
        wires = [c for c in connections.values()
                 if ports[c['from']].get('kind') == 'signal'
                 and {c['from'].split('.')[0], c['to'].split('.')[0]} == {controller, pid}]
        if len(wires) != 1:
            say(f'servo {pid}: needs one signal wire to {controller}, or a place on the bus')

    # Whatever feeds the controller feeds the servos through it, so once the
    # supply's voltage is a number, every servo has to be able to take it.
    feeds = [ports[c['from']].get('volts') for c in connections.values()
             if ports[c['from']].get('kind') == 'power'
             and c['to'].split('.')[0] == controller]
    for volts in (v for v in feeds if _number(v)):
        for pid in sorted(on_bus):
            for port in servos[pid].get('ports') or []:
                accepts = port.get('accepts')
                if _range(accepts) and not accepts[0] <= volts <= accepts[1]:
                    say(f'servo {pid}: takes {accepts[0]} to {accepts[1]} V but the '
                        f'supply feeding its bus gives {volts} V')
                    break
    return errors


# ------------------------------------------------------------------ the diagram

def _node_rows(data):
    """
    The parts that have ports, in rows from the top: what plugs into the
    controller, the controller, then outwards along the wires. A level with
    more than two parts gets a row each, so the picture stays phone-wide.
    """
    parts = {p['id']: p for p in data['parts'] if p.get('ports')}
    controller = data['controller']
    near, sources = {}, []
    for conn in data['connections']:
        a, b = conn['from'].split('.')[0], conn['to'].split('.')[0]
        kind = next(p['kind'] for p in parts[a]['ports'] if p['id'] == conn['from'].split('.')[1])
        if kind in ('power', 'data'):
            other = a if b == controller else b
            if other not in sources:
                sources.append(other)
        else:
            near.setdefault(a, []).append(b)
            near.setdefault(b, []).append(a)
    levels = [sources, [controller]]
    seen = set(sources) | {controller}
    while True:
        following = []
        for node in levels[-1]:
            for other in near.get(node, []):
                if other not in seen:
                    seen.add(other)
                    following.append(other)
        if not following:
            break
        levels.append(following)
    rows = []
    for level in levels:
        if len(level) <= 2:
            rows.append(level)
        else:
            rows.extend([n] for n in level)
    return [r for r in rows if r], parts


WIDTH, BOX_H, GAP = 360, 46, 34


def wiring_svg(data, now=(), label='Wiring diagram'):
    """The wiring as inline SVG. `now` names the connections to pick out."""
    rows, parts = _node_rows(data)
    place = {}
    for r, row in enumerate(rows):
        y = 8 + r * (BOX_H + GAP)
        if len(row) == 1:
            place[row[0]] = (70, y, 220, r)
        else:
            for i, node in enumerate(row):
                place[node] = (14 + i * 176, y, 156, r)
    height = 8 + len(rows) * (BOX_H + GAP) - GAP + 8
    ports = {f'{p["id"]}.{q["id"]}': q for p in data['parts'] for q in p.get('ports') or []}
    cables = {p['id']: p['name'] for p in data['parts'] if p.get('kind') == 'cable'}
    wires, lane = [], 0
    for conn in data['connections']:
        a, b = (conn[side].split('.')[0] for side in ('from', 'to'))
        ax, ay, aw, ar = place[a]
        bx, by, bw, br = place[b]
        if ar > br:
            (ax, ay, aw, ar), (bx, by, bw, br) = (bx, by, bw, br), (ax, ay, aw, ar)
        if br - ar == 1:
            x1, y1, x2, y2 = ax + aw / 2, ay + BOX_H, bx + bw / 2, by
            mid = (y1 + y2) / 2
            path = f'M{x1:g},{y1:g} C{x1:g},{mid:g} {x2:g},{mid:g} {x2:g},{y2:g}'
        else:
            # Past other rows: out of the left side, down a lane, back in.
            edge = 60 - (lane % 6) * 9
            lane += 1
            x1, y1, x2, y2 = ax, ay + BOX_H / 2, bx, by + BOX_H / 2
            path = f'M{x1:g},{y1:g} H{edge:g} V{y2:g} H{x2:g}'
        source = ports[conn['from']]
        classes = f'wire k-{source["kind"]}'
        if UNRESOLVED in (source.get('volts'), ports[conn['to']].get('accepts')) \
                and source['kind'] == 'power':
            classes += ' held'
        if conn['id'] in now:
            classes += ' now'
        title = f'{parts[a]["name"]} to {parts[b]["name"]}: {cables.get(conn["cable"], "")}'
        wires.append(
            f'<g class="{classes}" tabindex="0"><title>{esc(title)}</title>'
            f'<path class="hit" d="{path}"/><path class="line" d="{path}"/>'
            f'<circle cx="{x1:g}" cy="{y1:g}" r="4"/><circle cx="{x2:g}" cy="{y2:g}" r="4"/></g>')
    boxes = []
    for node, (x, y, w, _) in place.items():
        part = parts[node]
        sub = (f'id {part["bus_id"]} · {part.get("joint", "")}'.rstrip(' ·')
               if part.get('bus_id') is not None else part.get('kind', ''))
        name = part['name'].split(',')[0]
        boxes.append(
            f'<g class="node n-{esc(part["kind"])}"><rect x="{x}" y="{y}" width="{w}" '
            f'height="{BOX_H}" rx="9"/><text class="t" x="{x + w / 2:g}" y="{y + 20}">'
            f'{esc(name)}</text><text class="s" x="{x + w / 2:g}" y="{y + 36}">{esc(sub)}</text></g>')
    return (f'<svg class="wiring{" focus" if now else ""}" viewBox="0 0 {WIDTH} {height}" '
            f'role="group" aria-label="{esc(label)}">' + ''.join(boxes) + ''.join(wires)
            + '</svg>')


def wiring_figure(data, now=()):
    kinds = {p['kind'] for part in data['parts'] for p in part.get('ports') or []}
    names = {'power': 'power', 'data': 'USB data', 'bus': 'servo bus', 'signal': 'servo signal'}
    legend = ''.join(f'<li class="k-{k}">{names[k]}</li>' for k in PORT_KINDS if k in kinds)
    held = ' A dashed wire is one whose voltage is not settled.' \
        if data.get('questions') else ''
    return (f'<figure class="wiringfig">{wiring_svg(data, now)}'
            f'<figcaption><ul class="legend">{legend}</ul>What connects to what, not how the '
            f'cables are routed, and not an electrical simulation.{held} Point at or tab to a '
            f'wire to pick it out.</figcaption></figure>')


# ------------------------------------------------------------------ pages

def page_name(step):
    return f'build-{step["id"]}.html'


def _table(head, rows):
    cells = ''.join(f'<th>{h}</th>' for h in head)
    body = ''.join('<tr>' + ''.join(f'<td>{c}</td>' for c in row) + '</tr>' for row in rows)
    return f'<div class="tablewrap"><table><tr>{cells}</tr>{body}</table></div>'


def _hold_box(data, qid, inline):
    q = data['questions'][qid]
    return (f'<div class="holdbox"><b>On hold: {esc(q["title"])}</b>'
            f'<p>{inline(q["detail"])}</p><p><strong>Settled by:</strong> '
            f'{inline(q["settled_by"])}</p></div>')


def _parts_section(data, inline):
    out = []
    for kind, heading in KINDS:
        items = [p for p in data['parts'] if p.get('kind') == kind and not p.get('supplied')]
        if not items:
            continue
        rows = []
        for p in items:
            detail = []
            if p.get('file'):
                detail.append(f'<code>{esc(p["file"])}</code>')
            if p.get('model'):
                detail.append(esc(p['model']))
            if p.get('notes'):
                detail.append(inline(p['notes']))
            row = [esc(p['name']), '<br>'.join(detail)]
            if kind != 'tool':
                row.insert(1, str(p['qty']))
            rows.append(row)
        head = ['Tool', 'Notes'] if kind == 'tool' else ['Part', 'Qty', 'Details']
        out.append(f'<h3>{heading}</h3>' + _table(head, rows))
    return ''.join(out)


def _connections_table(data):
    parts = {p['id']: p for p in data['parts']}
    rows = [[esc(parts[c['from'].split('.')[0]]['name']),
             esc(parts[c['to'].split('.')[0]]['name']),
             esc(parts[c['cable']]['name'])] for c in data['connections']]
    return _table(['From', 'To', 'Cable'], rows)


def overview_page(data, inline):
    steps = data['steps']
    built = sum(s['verified'] == 'built' for s in steps)
    held = sum(bool(s.get('hold')) for s in steps)
    status = ('<div class="note"><strong>Nobody on this project has built this yet.</strong> '
              'The steps come from the designers\' guide; where it is unclear, the step says so.'
              '</div>' if not built else
              f'<div class="note"><strong>{built} of {len(steps)} steps have been built '
              f'here.</strong> The rest come from the designers\' guide.</div>')
    out = ['<div class="eyebrow">Hands-on build</div>', f'<h1>{esc(data["title"])}</h1>',
           f'<p class="lede">{inline(data["summary"])}</p>', status]
    open_ids = list(data.get('questions') or {})
    if open_ids:
        out.append(f'<h2>Before you start</h2><p>{held} of {len(steps)} steps are on hold. '
                   f'<strong>Do not power the arm</strong> until this is settled.</p>')
        out.extend(_hold_box(data, qid, inline) for qid in open_ids)
    out.append('<h2>Steps</h2>')
    number = 0
    for group, heading in GROUPS:
        items = []
        for step in steps:
            if step['group'] != group:
                continue
            number += 1
            badge = ' <span class="badge-hold">on hold</span>' if step.get('hold') else ''
            items.append(f'<li><a href="{page_name(step)}"><span class="n">{number:02d}</span>'
                         f'<b>{esc(step["title"])}</b>{badge}'
                         f'<span class="d">{inline(step["summary"])}</span></a></li>')
        if items:
            out.append(f'<h3>{heading}</h3><ol class="buildsteps">{"".join(items)}</ol>')
    out.append('<h2>Parts and tools</h2>' + _parts_section(data, inline))
    out.append('<h2>Wiring</h2>' + wiring_figure(data) + _connections_table(data))
    links = ''.join(f'<li><a href="{esc(url)}">{esc(url)}</a></li>'
                    for url in data['sources'].values())
    out.append(f'<h2>Sources</h2><ul>{links}</ul>')
    return ''.join(out)


def step_page(data, position, inline):
    steps = data['steps']
    step = steps[position]
    parts = {p['id']: p for p in data['parts']}
    heading = dict(GROUPS)[step['group']]
    out = ['<div class="crumbs"><a href="build.html">' + esc(data['title']) + '</a></div>',
           f'<div class="eyebrow">Step {position + 1} of {len(steps)} &middot; {heading}</div>',
           f'<h1>{esc(step["title"])}</h1>', f'<p class="lede">{inline(step["summary"])}</p>']
    if step['verified'] == 'built':
        out.append(f'<p class="provenance built">Built here on {step["built"]["date"]}: '
                   f'{inline(step["built"]["note"])}</p>')
    else:
        out.append(f'<p class="provenance">From the <a href="{esc(data["sources"][step["source"]])}">'
                   f'designers\' guide</a>, not yet built here.</p>')
    if step.get('hold'):
        out.append(_hold_box(data, step['hold'], inline))
        out.append('<p>There are no instructions on this page until that is settled.</p>')
    else:
        # A servo fitted here whose id is set in a held step: say so before
        # the screws go in.
        waiting = [s for s in steps if s.get('hold')
                   and set(s.get('sets_ids') or []) & set(step.get('fits') or [])]
        for other in waiting:
            out.append(f'<div class="note"><strong>This motor needs its id first.</strong> '
                       f'<a href="{page_name(other)}">{esc(other["title"])}</a> is on hold. '
                       f'The guide sets ids before assembly, so wait, or expect to set this '
                       f'one later with only this motor on the board.</div>')
    if step.get('uses') or step.get('tools'):
        rows = [[esc(parts[pid]['name']), str(qty)]
                for pid, qty in (step.get('uses') or {}).items()]
        out.append('<h2>You need</h2>' + (_table(['Part', 'Qty'], rows) if rows else ''))
        if step.get('tools'):
            out.append('<p>Tools: ' + '; '.join(esc(parts[t]['name']) for t in step['tools'])
                       + '.</p>')
    if step.get('do'):
        items = ''.join(f'<li>{inline(d)}</li>' for d in step['do'])
        out.append(f'<h2>Do it</h2><ol class="builddo">{items}</ol>')
    for key, title in (('warnings', 'Watch out'), ('unclear', 'What the guide leaves unclear')):
        if step.get(key):
            items = ''.join(f'<li>{inline(d)}</li>' for d in step[key])
            out.append(f'<h2>{title}</h2><ul>{items}</ul>')
    if step.get('connects'):
        out.append('<h2>Wiring in this step</h2>'
                   + wiring_figure(data, now=() if step.get('hold') else step['connects']))
    if step.get('check'):
        out.append(f'<h2>Checkpoint</h2><p>{inline(step["check"])}</p>')
    pager = []
    for offset, cls, word in ((-1, 'prev', 'Previous'), (1, 'next', 'Next')):
        other = position + offset
        if 0 <= other < len(steps):
            pager.append(f'<a class="{cls}" href="{page_name(steps[other])}">'
                         f'<small>{word}</small>{esc(steps[other]["title"])}</a>')
    out.append(f'<div class="pager">{"".join(pager)}</div>')
    return ''.join(out)


def pages(data, inline):
    """Every page, as (file name, title, body)."""
    yield 'build.html', data['title'], overview_page(data, inline)
    for position, step in enumerate(data['steps']):
        yield page_name(step), f'{step["title"]} · Build', step_page(data, position, inline)


STYLE = """
.tablewrap { overflow-x: auto; }
.holdbox { border: 2px solid #c98a1b; border-radius: 12px; padding: 12px 16px 4px; margin: 16px 0;
           background: color-mix(in srgb, #c98a1b 10%, var(--panel)); }
.holdbox p { margin: 6px 0 10px; }
.badge-hold { font: 600 10.5px/1 var(--mono); text-transform: uppercase; letter-spacing: .05em;
              border: 1px solid #c98a1b; color: #c98a1b; border-radius: 999px; padding: 3px 7px; }
ol.buildsteps { list-style: none; padding: 0; display: grid; gap: 8px; }
ol.buildsteps li { margin: 0; }
ol.buildsteps a { display: block; position: relative; padding: 10px 14px 10px 48px;
                  border: 1px solid var(--line); border-radius: 10px; background: var(--panel);
                  color: var(--ink); text-decoration: none; }
ol.buildsteps a:hover { border-color: var(--accent); }
ol.buildsteps .n { position: absolute; left: 14px; top: 12px; font: 600 13px/1.6 var(--mono);
                   color: var(--violet); }
ol.buildsteps b { font: 600 16px/1.4 var(--serif); margin-right: 8px; }
ol.buildsteps .d { display: block; color: var(--dim); font-size: 14px; }
ol.builddo li { margin: 8px 0; }
.provenance { color: var(--dim); font-size: 14px; }
.wiringfig { margin: 14px 0; }
svg.wiring { display: block; width: 100%; max-width: 420px; height: auto; margin: 0 auto; }
.wiring .node rect { fill: var(--panel); stroke: var(--line); stroke-width: 1.5; }
.wiring .node.n-servo rect { stroke: var(--teal); }
.wiring text { text-anchor: middle; fill: var(--ink); }
.wiring text.t { font: 600 13.5px/1 var(--serif); }
.wiring text.s { font: 10.5px/1 var(--mono); fill: var(--dim); }
.wiring .line { fill: none; stroke: var(--wc); stroke-width: 2.5; }
.wiring .hit { fill: none; stroke: transparent; stroke-width: 14; }
.wiring circle { fill: var(--wc); }
.wiring .held .line { stroke-dasharray: 6 5; }
.wiring .wire { cursor: pointer; outline: none; }
.wiring .wire:hover .line, .wiring .wire:focus .line, .wiring .wire.now .line { stroke-width: 5.5; }
.wiring .wire:hover circle, .wiring .wire:focus circle, .wiring .wire.now circle { r: 7px; }
.wiring.focus .wire:not(.now):not(:hover):not(:focus) { opacity: .3; }
.k-power { --wc: #e0574f; } .k-data { --wc: var(--accent); }
.k-bus { --wc: var(--teal); } .k-signal { --wc: var(--violet); }
.wiringfig figcaption { color: var(--dim); font-size: 13.5px; text-align: center; }
ul.legend { list-style: none; padding: 0; margin: 8px 0 4px; display: flex; flex-wrap: wrap;
            justify-content: center; gap: 4px 16px; }
ul.legend li::before { content: ""; display: inline-block; width: 18px; height: 3px;
                       vertical-align: middle; margin-right: 6px; background: var(--wc); }
"""
