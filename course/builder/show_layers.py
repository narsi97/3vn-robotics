"""The `layers` kind of a lesson's `show:`: a Dockerfile's stages and layers.

Drawn from the Dockerfile itself at build time, so the picture cannot drift
from the file. What it models is Docker's layer-cache rule in its simplest
form: an instruction is rebuilt when its own inputs changed or when any
instruction before it in the same stage was; a stage is rebuilt from its
first instruction when the stage it is built FROM was, and a COPY --from
rebuilds when the stage it copies from did. What it leaves out on purpose
(and says so under the picture): .dockerignore, build args, cache mounts,
and the content-hash check Docker does on COPY (here a path "covers" a
changed file by name only). Standard library only: the course check runs
in a bare python:3.12-alpine.
"""

import fnmatch
import json
import re
from html import escape as _attr
from pathlib import Path, PurePosixPath

KEYS = ('dockerfile', 'target', 'change', 'note')
SCRIPT = 'show/layers.js'

HONEST = ("Docker's layer cache, simplified: no .dockerignore, build args "
          "or cache mounts.")

_HEREDOC = re.compile(r'<<-?\s*(["\']?)([A-Za-z_][\w-]*)\1')
_GLOB = re.compile(r'[*?\[]')


# ---------------------------------------------------------------- parsing

def _instructions(text):
    """Logical instructions of a Dockerfile: continuations joined, comments
    dropped (also inside a continuation, which Docker allows), heredoc bodies
    kept apart so they cannot be mistaken for instructions."""
    lines = text.splitlines()
    out = []
    i = 0
    while i < len(lines):
        raw = lines[i].strip()
        i += 1
        if not raw or raw.startswith('#'):
            continue
        start = i
        parts = []
        cur = raw
        while True:
            cont = cur.endswith('\\')
            parts.append(cur[:-1].rstrip() if cont else cur)
            if not cont:
                break
            # A continuation survives blank and comment lines between.
            while i < len(lines) and (not lines[i].strip()
                                      or lines[i].strip().startswith('#')):
                i += 1
            if i >= len(lines):
                break
            cur = lines[i].strip()
            i += 1
        head = parts[0].split(None, 1)
        op = head[0].upper()
        first = head[1] if len(head) > 1 else ''
        plines = ([first] if first else []) + parts[1:]
        args = ' '.join(plines)
        body = []
        if op in ('RUN', 'COPY', 'ADD'):
            # Heredocs only as far as needed not to break: swallow the body
            # up to each delimiter so its lines are not read as instructions.
            for m in _HEREDOC.finditer(args):
                delim = m.group(2)
                while i < len(lines):
                    b = lines[i]
                    i += 1
                    if b.strip() == delim:
                        break
                    body.append(b.strip())
        out.append({'op': op, 'args': args, 'lines': plines, 'body': body,
                    'lineno': start})
    return out


def _split_args(args):
    if args.startswith('['):
        try:
            v = json.loads(args)
            if isinstance(v, list):
                return [str(x) for x in v]
        except ValueError:
            pass
    return args.split()


def parse(text):
    """Stages of a Dockerfile, in order. Each stage:
    {name, index, base, base_stage, instrs}; base_stage is the stage this one
    is built FROM, or None when it starts from an external image. Each
    instruction has op, args, label, lines, plus for COPY/ADD: srcs (paths
    from the build context; empty for COPY --from) and from_stage."""
    stages = []
    for ins in _instructions(text):
        op = ins['op']
        if op == 'FROM':
            toks = [t for t in ins['args'].split() if not t.startswith('--')]
            if not toks:
                continue
            image = toks[0]
            name = str(len(stages))
            if len(toks) >= 3 and toks[1].upper() == 'AS':
                name = toks[2].lower()
            known = {s['name'] for s in stages}
            stages.append({'name': name, 'index': len(stages), 'base': image,
                           'base_stage': image.lower() if image.lower() in known
                           else None,
                           'instrs': []})
            continue
        if not stages:
            continue  # ARG before the first FROM: global, not a layer
        stage = stages[-1]
        ins['srcs'] = []
        ins['from_stage'] = None
        ins['from_image'] = None
        if op in ('COPY', 'ADD'):
            toks = _split_args(ins['args'])
            flags = [t for t in toks if t.startswith('--')]
            rest = [t for t in toks if not t.startswith('--')]
            for f in flags:
                if f.lower().startswith('--from='):
                    ref = f.split('=', 1)[1]
                    byname = {s['name']: s['name'] for s in stages[:-1]}
                    if ref.lower() in byname:
                        ins['from_stage'] = ref.lower()
                    elif ref.isdigit() and int(ref) < len(stages) - 1:
                        ins['from_stage'] = stages[int(ref)]['name']
                    else:
                        ins['from_image'] = ref
            ins['dest'] = rest[-1] if rest else ''
            if ins['from_stage'] is None and ins['from_image'] is None:
                # `<<EOF` sources are inline content, not files.
                ins['srcs'] = [t for t in rest[:-1] if not t.startswith('<<')]
        ins['label'] = _label(ins)
        stage['instrs'].append(ins)
    return stages


def _label(ins):
    op = ins['op']
    if op in ('COPY', 'ADD'):
        toks = [t for t in _split_args(ins['args']) if not t.startswith('--')]
        if len(toks) >= 2:
            return '%s → %s' % (', '.join(toks[:-1]), toks[-1])
        return ' '.join(toks)
    if op != 'RUN':
        return ins['args']
    # RUN: its first meaningful line (not blank, not a comment, not a
    # `set -e` preamble), whether written inline, continued, or as a heredoc.
    cands = list(ins['lines']) + list(ins['body'])
    for c in cands:
        c = c.strip()
        c = re.sub(r'^&&\s*', '', c).rstrip('\\').strip()
        if not c or c.startswith('#') or re.match(r'^set\s+-', c):
            continue
        if _HEREDOC.fullmatch(c) or re.fullmatch(r'(ba|da)?sh\s+<<.*', c):
            continue
        return c
    return ins['args']


# ---------------------------------------------------------------- the graph

def edges(stages):
    """(child, parent, kind) for every FROM <stage> ('from') and every
    COPY --from=<stage> ('copy'), once each."""
    out = []
    for s in stages:
        if s['base_stage']:
            out.append((s['name'], s['base_stage'], 'from'))
        for ins in s['instrs']:
            e = (s['name'], ins['from_stage'], 'copy')
            if ins['from_stage'] and e not in out:
                out.append(e)
    return out


def _by_name(stages):
    return {s['name']: s for s in stages}


def depends_on(stages, target):
    """The target and every stage it needs, through FROM and COPY --from."""
    by = _by_name(stages)
    seen = []
    todo = [target]
    while todo:
        n = todo.pop()
        if n in seen or n not in by:
            continue
        seen.append(n)
        if by[n]['base_stage']:
            todo.append(by[n]['base_stage'])
        todo += [i['from_stage'] for i in by[n]['instrs'] if i['from_stage']]
    return seen


def chain(stages, target):
    """The target's base stages, outermost first, then the target."""
    by = _by_name(stages)
    out = []
    n = target
    while n in by:
        out.append(n)
        n = by[n]['base_stage']
        if n in out:
            break
    return out[::-1]


def _norm(p):
    p = p.strip()
    while p.startswith('./'):
        p = p[2:]
    return p.strip('/')


def covers(src, changed):
    """Does a COPY source path take in the changed file? Whole-path and
    directory-prefix matches both ways, so a changed directory touches the
    files copied from inside it and a copied directory takes in its files."""
    s, c = _norm(src), _norm(changed)
    if s in ('', '.'):
        return True
    if _GLOB.search(s):
        parts = c.split('/')
        return any(fnmatch.fnmatchcase('/'.join(parts[:k]), s)
                   for k in range(1, len(parts) + 1))
    return c == s or c.startswith(s + '/') or s.startswith(c + '/')


def first_rebuilt(stages, changed):
    """{stage name: index of its first rebuilt instruction, or None}."""
    by = _by_name(stages)
    memo = {}

    def first(name, busy=()):
        if name in memo:
            return memo[name]
        if name in busy or name not in by:
            return None
        st = by[name]
        res = None
        if st['base_stage'] and first(st['base_stage'], busy + (name,)) is not None:
            res = 0
        else:
            for k, ins in enumerate(st['instrs']):
                hit = any(covers(p, changed) for p in ins['srcs'])
                if ins['from_stage']:
                    hit = first(ins['from_stage'], busy + (name,)) is not None
                if hit:
                    res = k
                    break
        memo[name] = res
        return res

    return {s['name']: first(s['name']) for s in stages}


def copy_sources(stages, target):
    """Context paths copied anywhere the target needs, in file order."""
    by = _by_name(stages)
    out = []
    for n in sorted(depends_on(stages, target),
                    key=lambda n: by[n]['index']):
        for ins in by[n]['instrs']:
            for p in ins['srcs']:
                if p not in out:
                    out.append(p)
    return out


# ---------------------------------------------------------------- validate

def _read(spec, root):
    """(stages, error) for the spec's dockerfile; error is a sentence."""
    df = spec.get('dockerfile')
    if not isinstance(df, str) or not df.strip():
        return None, "A layers show needs `dockerfile:`, the path of a Dockerfile."
    pp = PurePosixPath(df)
    if pp.is_absolute() or '..' in pp.parts or pp.parts[:1] != ('docker',):
        return None, ("`dockerfile: %s` must be a path under docker/, "
                      "which is what the site image carries." % df)
    path = Path(root) / df
    if not path.is_file():
        return None, "`dockerfile: %s` does not exist in the repository." % df
    try:
        stages = parse(path.read_text(encoding='utf-8'))
    except (OSError, UnicodeDecodeError) as e:
        return None, "`dockerfile: %s` could not be read: %s." % (df, e)
    if not stages:
        return None, "`dockerfile: %s` has no FROM line, so no stages." % df
    return stages, None


def validate(spec, lesson, root):
    errs = []
    stages, err = _read(spec, root)
    if err:
        errs.append(err)
    target = spec.get('target')
    if not isinstance(target, str) or not target.strip():
        errs.append("A layers show needs `target:`, the name of a stage.")
    elif stages is not None and target.lower() not in _by_name(stages):
        errs.append("`target: %s` is not a stage of %s; its stages are %s."
                    % (target, spec.get('dockerfile'),
                       ', '.join(s['name'] for s in stages)))
    change = spec.get('change', [])
    if change is None:
        change = []
    if not isinstance(change, list) or not all(isinstance(c, str) for c in change):
        errs.append("`change:` must be a list of file paths.")
    else:
        # A path is real if it is on disk or the Dockerfile copies it
        # somewhere. Not "on disk" alone: the site image does not carry
        # docker/entrypoint.sh. Not "copied by the target" alone either: a
        # lesson may offer a file the target never copies, on purpose, to
        # show that changing it rebuilds nothing (src/ in the dev image is
        # bind-mounted). A typo is neither, and fails.
        everywhere = ([p for s in stages for i in s['instrs'] for p in i['srcs']]
                      if stages is not None else [])
        for c in change:
            pp = PurePosixPath(c)
            if pp.is_absolute() or '..' in pp.parts:
                errs.append("`change: %s` must be a path inside the repository." % c)
            elif not (Path(root) / c).exists() and not any(covers(s, c) for s in everywhere):
                errs.append("`change: %s` is neither in the repository nor copied by "
                            "the Dockerfile." % c)
    note = spec.get('note')
    if note is not None and not isinstance(note, str):
        errs.append("`note:` must be text.")
    return errs


# ---------------------------------------------------------------- render

def _depths(stages):
    by = _by_name(stages)
    memo = {}

    def d(n):
        if n not in memo:
            memo[n] = 0
            deps = [by[n]['base_stage']] if by[n]['base_stage'] else []
            deps += [i['from_stage'] for i in by[n]['instrs'] if i['from_stage']]
            memo[n] = 1 + max([d(x) for x in deps]) if deps else 0
        return memo[n]

    return {s['name']: d(s['name']) for s in stages}


def _svg(stages, target, needed, esc):
    """Stages as nodes, rows by how far each is from a plain image; FROM is a
    solid line, COPY --from a dashed one. Decorative: the same facts are in
    the list under it, so it is aria-hidden."""
    depth = _depths(stages)
    rows = {}
    for s in stages:
        rows.setdefault(depth[s['name']], []).append(s['name'])
    width, gap, h, vgap = 340, 10, 28, 30
    widest = max(len(r) for r in rows.values())
    w = min(150, (width - (widest - 1) * gap) // widest)
    pos = {}
    for d, names in rows.items():
        total = len(names) * w + (len(names) - 1) * gap
        x0 = (width - total) // 2
        for k, n in enumerate(names):
            pos[n] = (x0 + k * (w + gap), 4 + d * (h + vgap))
    height = 8 + (max(rows) + 1) * h + max(rows) * vgap
    out = ['<svg class="ly-svg" viewBox="0 0 %d %d" aria-hidden="true" '
           'focusable="false">' % (width, height)]
    for child, parent, kind in edges(stages):
        cx, cy = pos[child][0] + w // 2, pos[child][1]
        px, py = pos[parent][0] + w // 2, pos[parent][1] + h
        my = (cy + py) / 2
        out.append('<path class="ly-edge ly-edge-%s" data-child="%s" '
                   'd="M%d %d C%d %s %d %s %d %d"/>'
                   % (kind, _attr(child), px, py, px, my, cx, my, cx, cy))
    for s in stages:
        n = s['name']
        x, y = pos[n]
        cls = 'ly-node'
        if n == target:
            cls += ' is-target'
        elif n in needed:
            cls += ' is-dep'
        out.append('<g class="%s" data-stage="%s"><rect x="%d" y="%d" '
                   'width="%d" height="%d" rx="6"/><text x="%d" y="%d" '
                   'text-anchor="middle">%s</text></g>'
                   % (cls, _attr(n), x, y, w, h, x + w // 2, y + 18,
                      esc(n if len(n) <= 18 else n[:17] + '…')))
    out.append('</svg>')
    return ''.join(out)


def render(spec, lesson, root, esc, inline):
    stages, err = _read(spec, root)
    if err:
        raise ValueError(err)
    target = str(spec['target']).lower()
    by = _by_name(stages)
    needed = depends_on(stages, target)
    ch = chain(stages, target)
    # `src/` in the lesson and `src` in a COPY are the same folder: one button.
    files, seen = [], set()
    for f in list(spec.get('change') or []) + copy_sources(stages, target):
        if f.rstrip('/') not in seen:
            seen.add(f.rstrip('/'))
            files.append(f)

    model = [{'name': s['name'], 'base': s['base_stage'],
              'layers': [{'op': i['op'], 'srcs': i['srcs'],
                          'from': i['from_stage']} for i in s['instrs']]}
             for s in stages if s['name'] in needed]
    n_layers = sum(len(by[n]['instrs']) for n in ch)

    # A div, not a figure: build_show.render_show wraps every kind in the
    # one <figure class="show show-layers"> and adds its caption.
    h = ['<div data-show="layers" '
         'data-target="%s" data-chain="%s" data-files="%s" data-model="%s">'
         % (_attr(target), _attr(json.dumps(ch)), _attr(json.dumps(files)),
            _attr(json.dumps(model, separators=(',', ':'))))]
    h.append('<p class="ly-title">Stages of <code>%s</code>, built '
             'up to <code>%s</code>.</p>'
             % (esc(spec['dockerfile']), esc(target)))
    h.append(_svg(stages, target, needed, esc))
    h.append('<ul class="ly-stages">')
    for s in stages:
        n = s['name']
        bits = ['FROM <code>%s</code>' % esc(s['base'])]
        for c, p, k in edges(stages):
            if c == n and k == 'copy':
                bits.append('copies from <code>%s</code>' % esc(p))
        mark = (' <b class="ly-tag">target</b>' if n == target else
                ' <b class="ly-tag">needed</b>' if n in needed else '')
        h.append('<li class="ly-s%s" data-stage="%s"><code>%s</code>%s '
                 '<span class="ly-from">%s</span></li>'
                 % (' is-target' if n == target else
                    ' is-dep' if n in needed else '', _attr(n), esc(n), mark,
                    '; '.join(bits)))
    h.append('</ul>')
    h.append('<p class="ly-key">Stage by stage, top to bottom: a solid line '
             'is <code>FROM</code>, a dashed one is <code>COPY --from</code>. '
             'Stages the target does not use are dimmed.</p>')
    h.append('<div class="ly-stack">')
    for n in ch:
        st = by[n]
        h.append('<section class="ly-stage" data-stage="%s">'
                 '<h4>Stage <code>%s</code> <span class="ly-from">from '
                 '<code>%s</code></span></h4><ol>'
                 % (_attr(n), esc(n), esc(st['base'])))
        for k, ins in enumerate(st['instrs']):
            extra = ''
            if ins['from_stage'] or ins['from_image']:
                extra = ' <span class="ly-chip">from %s</span>' % esc(
                    ins['from_stage'] or ins['from_image'])
            more = ''
            if ins['op'] == 'RUN':
                n_more = len(ins['lines']) + len(ins['body']) - 1
                if n_more > 0:
                    more = (' <span class="ly-more">+%d more line%s</span>'
                            % (n_more, '' if n_more == 1 else 's'))
            h.append('<li class="ly-layer" data-stage="%s" data-i="%d">'
                     '<span class="ly-op">%s</span>%s '
                     '<code class="ly-text">%s</code>%s'
                     '<span class="ly-state"></span></li>'
                     % (_attr(n), k, esc(ins['op']), extra,
                        esc(ins['label']), more))
        if not st['instrs']:
            h.append('<li class="ly-layer ly-empty">no instructions after '
                     'FROM</li>')
        h.append('</ol></section>')
    h.append('</div>')
    h.append('<p class="ly-filelist">%d layers in this stack. With JavaScript '
             'you can pick a file and see which of them rebuild; files '
             'offered: %s.</p>'
             % (n_layers, ', '.join('<code>%s</code>' % esc(f) for f in files)
                or 'none'))
    h.append('</div>')
    return ''.join(h)


def caption(spec, lesson, root):
    return HONEST


STYLE = r"""
.show-layers{margin:1.4rem 0;min-width:0;max-width:100%}
.show-layers .ly-title{color:var(--dim);font-size:.9rem;margin-bottom:.5rem}
.show-layers .ly-svg{display:block;width:100%;max-width:340px;height:auto;margin:0 auto .5rem}
.show-layers .ly-node rect{fill:var(--sunken);stroke:var(--line);stroke-width:1}
.show-layers .ly-node text{fill:var(--dim);font:12px var(--mono)}
.show-layers .ly-node.is-dep rect{stroke:var(--teal);fill:var(--panel)}
.show-layers .ly-node.is-dep text{fill:var(--ink)}
.show-layers .ly-node.is-target rect{stroke:var(--accent);stroke-width:2;fill:var(--panel)}
.show-layers .ly-node.is-target text{fill:var(--ink);font-weight:700}
.show-layers .ly-node.is-rebuilt rect{stroke:var(--warn);stroke-width:2.5}
.show-layers .ly-edge{fill:none;stroke:var(--line);stroke-width:1.5}
.show-layers .ly-edge-copy{stroke:var(--violet);stroke-dasharray:5 4}
.show-layers .ly-stages{list-style:none;margin:.3rem 0;padding:0;font-size:.85rem}
.show-layers .ly-stages li{padding:.15rem 0;overflow-wrap:anywhere;color:var(--dim)}
.show-layers .ly-stages li.is-target,.show-layers .ly-stages li.is-dep{color:var(--ink)}
.show-layers .ly-tag{font-size:.7rem;text-transform:uppercase;letter-spacing:.04em;color:var(--teal);margin:0 .25rem}
.show-layers .is-target .ly-tag{color:var(--accent)}
.show-layers .ly-key,.show-layers .ly-filelist{color:var(--dim);font-size:.82rem;overflow-wrap:anywhere}
.show-layers .ly-stack{margin:.8rem 0;min-width:0}
.show-layers .ly-stage{border:1px solid var(--line);border-radius:8px;background:var(--panel);margin:0 0 .6rem;padding:.5rem .6rem;min-width:0}
.show-layers .ly-stage h4{margin:0 0 .35rem;font-size:.85rem}
.show-layers .ly-from{color:var(--dim);font-weight:400}
.show-layers .ly-stage ol{list-style:none;margin:0;padding:0}
.show-layers .ly-layer{display:flex;flex-wrap:wrap;align-items:baseline;gap:.25rem .5rem;padding:.3rem .4rem;margin:.2rem 0;border-left:4px solid var(--line);background:var(--sunken);border-radius:4px;min-width:0}
.show-layers .ly-op{font:700 .72rem var(--mono);color:var(--accent);min-width:3.2em}
.show-layers .ly-text{font:.8rem var(--mono);flex:1 1 12rem;min-width:0;overflow-wrap:anywhere;white-space:pre-wrap;background:none;padding:0}
.show-layers .ly-chip,.show-layers .ly-more{font-size:.72rem;color:var(--violet)}
.show-layers .ly-more{color:var(--dim)}
.show-layers .ly-state{font-size:.72rem;font-weight:700;margin-left:auto}
.show-layers .ly-layer.is-cached{border-left-color:var(--good)}
.show-layers .ly-layer.is-cached .ly-state{color:var(--good)}
.show-layers .ly-layer.is-rebuilt{border-left-color:var(--warn);background:var(--panel)}
.show-layers .ly-layer.is-rebuilt .ly-state{color:var(--warn)}
.show-layers.is-live .ly-filelist{display:none}
.show-layers .ly-files{display:flex;flex-wrap:wrap;gap:.4rem;margin:.6rem 0}
.show-layers .ly-files button{font:.78rem var(--mono);color:var(--ink);background:var(--sunken);border:1px solid var(--line);border-radius:6px;padding:.4rem .6rem;min-height:2.25rem;max-width:100%;overflow-wrap:anywhere;text-align:left;cursor:pointer}
.show-layers .ly-files button[aria-pressed="true"]{border-color:var(--warn);background:var(--panel);font-weight:700}
.show-layers .ly-files button:focus-visible{outline:3px solid var(--accent);outline-offset:2px}
.show-layers .ly-lead{margin:.6rem 0 0;font-size:.85rem;color:var(--dim)}
.show-layers .ly-summary{margin:.4rem 0;font-weight:700;color:var(--ink)}
@media (prefers-reduced-motion:no-preference){.show-layers .ly-layer{transition:background .15s,border-color .15s}}
"""
