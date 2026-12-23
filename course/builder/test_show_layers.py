"""Tests for the layers kind: each validate rule refused once, the real
Dockerfiles parsed, the invalidation rule, and the escaping.

Run from the repository root: python3 course/builder/test_show_layers.py
Standard library only; the node parity check is skipped without node.
"""
import html
import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
import show_layers as L  # noqa: E402

FIXTURE = r'''# syntax=docker/dockerfile:1
ARG BASE=alpine
FROM --platform=linux/amd64 ${BASE} as A
# a comment
COPY lib/util.py \
     lib/other.py /app/
RUN apt-get update && \
    # a comment inside a continuation
    apt-get install -y curl
COPY --chown=1:1 app/ /app/
RUN <<EOF
set -e
echo "FROM fake AS nope"
EOF

FROM A AS B
RUN echo b
COPY other/x.txt /x

FROM scratch AS C
COPY --from=A --chmod=755 /app /app
COPY ["conf/c.conf", "/etc/c.conf"]
RUN true
'''


def esc(t):
    return html.escape(str(t))


def inline(t):
    return esc(t)


class Parsing(unittest.TestCase):
    def test_real_dockerfile(self):
        st = L.parse((ROOT / 'docker/Dockerfile').read_text())
        self.assertEqual([s['name'] for s in st],
                         ['base', 'simdeps', 'ci', 'cad', 'dev', 'builder',
                          'runtime'])
        e = L.edges(st)
        self.assertIn(('ci', 'simdeps', 'from'), e)
        self.assertIn(('builder', 'simdeps', 'from'), e)
        self.assertIn(('runtime', 'builder', 'copy'), e)
        self.assertEqual(len([x for x in e if x[2] == 'copy']), 1)
        self.assertEqual(L.chain(st, 'runtime'), ['base', 'runtime'])
        self.assertEqual(L.chain(st, 'dev'),
                         ['base', 'simdeps', 'ci', 'cad', 'dev'])
        self.assertEqual(set(L.depends_on(st, 'runtime')),
                         {'runtime', 'base', 'builder', 'simdeps'})

    def test_site_dockerfile(self):
        st = L.parse((ROOT / 'docker/Dockerfile.site').read_text())
        self.assertEqual(len(st), 2)
        self.assertEqual(st[0]['name'], 'build')
        self.assertEqual(L.edges(st), [(st[1]['name'], 'build', 'copy')])

    def test_fixture(self):
        st = L.parse(FIXTURE)
        self.assertEqual([s['name'] for s in st], ['a', 'b', 'c'])
        self.assertEqual(st[1]['base_stage'], 'a')
        a = st[0]['instrs']
        self.assertEqual(a[0]['srcs'], ['lib/util.py', 'lib/other.py'])
        # continuation lines joined, comment inside it dropped
        self.assertEqual(a[1]['args'],
                         'apt-get update && apt-get install -y curl')
        self.assertEqual(a[2]['srcs'], ['app/'])  # --chown skipped
        # heredoc: label is its first meaningful line, body is not parsed
        self.assertEqual(a[3]['label'], 'echo "FROM fake AS nope"')
        self.assertEqual(len(st[0]['instrs']), 4)
        c = st[2]['instrs']
        self.assertEqual(c[0]['from_stage'], 'a')
        self.assertEqual(c[0]['srcs'], [])
        self.assertEqual(c[1]['srcs'], ['conf/c.conf'])  # JSON form
        self.assertIn(('c', 'a', 'copy'), L.edges(st))


class Invalidation(unittest.TestCase):
    def setUp(self):
        self.st = L.parse(FIXTURE)

    def test_change_in_a(self):
        r = L.first_rebuilt(self.st, 'lib/other.py')
        self.assertEqual(r, {'a': 0, 'b': 0, 'c': 0})
        r = L.first_rebuilt(self.st, 'app/main.py')
        self.assertEqual(r['a'], 2)           # earlier layers cached
        self.assertEqual(r['b'], 0)           # built FROM a
        self.assertEqual(r['c'], 0)           # COPY --from=a is its first

    def test_change_in_b_only(self):
        r = L.first_rebuilt(self.st, 'other/x.txt')
        self.assertEqual(r, {'a': None, 'b': 1, 'c': None})

    def test_copy_from_midway(self):
        r = L.first_rebuilt(self.st, 'conf/c.conf')
        self.assertEqual(r, {'a': None, 'b': None, 'c': 1})

    def test_nothing(self):
        r = L.first_rebuilt(self.st, 'unrelated.txt')
        self.assertEqual(set(r.values()), {None})

    def test_covers(self):
        self.assertTrue(L.covers('src', 'src/a/b.py'))
        self.assertTrue(L.covers('./src/', 'src/a.py'))
        self.assertTrue(L.covers('a/b.py', 'a/'))
        self.assertTrue(L.covers('.', 'x'))
        self.assertTrue(L.covers('scripts/*.sh', 'scripts/x.sh'))
        self.assertFalse(L.covers('scripts/*.sh', 'scripts/x.py'))
        self.assertFalse(L.covers('src', 'srcs/a.py'))

    @unittest.skipUnless(shutil.which('node'), 'node not installed')
    def test_js_agrees(self):
        model = [{'name': s['name'], 'base': s['base_stage'],
                  'layers': [{'op': i['op'], 'srcs': i['srcs'],
                              'from': i['from_stage']} for i in s['instrs']]}
                 for s in self.st]
        files = ['lib/other.py', 'app/main.py', 'other/x.txt', 'conf/c.conf',
                 'unrelated.txt', 'app/', 'lib']
        prog = ('const m=require(%s);const model=%s;'
                'console.log(JSON.stringify(%s.map(f=>m.firstRebuilt(model,f))))'
                % (json.dumps(str(HERE / 'show/layers.js')), json.dumps(model),
                   json.dumps(files)))
        out = subprocess.run(['node', '-e', prog], capture_output=True,
                             text=True, check=True).stdout
        for f, g in zip(files, json.loads(out)):
            want = {k: (-1 if v is None else v)
                    for k, v in L.first_rebuilt(self.st, f).items()}
            self.assertEqual(g, want, f)


class Validate(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        (self.tmp / 'docker').mkdir()
        (self.tmp / 'docker/Dockerfile').write_text(FIXTURE)
        (self.tmp / 'docker/empty').write_text('# nothing\n')
        (self.tmp / 'src').mkdir()
        (self.tmp / 'other.txt').write_text('x')
        self.addCleanup(shutil.rmtree, self.tmp, True)

    def v(self, **spec):
        return L.validate(spec, {}, self.tmp)

    def test_ok(self):
        self.assertEqual(self.v(dockerfile='docker/Dockerfile', target='b',
                                change=['src/'], note='x'), [])

    def test_refusals(self):
        good = dict(dockerfile='docker/Dockerfile', target='b')
        cases = [
            ({'target': 'b'}, 'needs `dockerfile:`'),
            ({**good, 'dockerfile': 'other.txt'}, 'under docker/'),
            ({**good, 'dockerfile': 'docker/../other.txt'}, 'under docker/'),
            ({**good, 'dockerfile': 'docker/missing'}, 'does not exist'),
            ({**good, 'dockerfile': 'docker/empty'}, 'no FROM'),
            ({'dockerfile': 'docker/Dockerfile'}, 'needs `target:`'),
            ({**good, 'target': 'zzz'}, 'is not a stage'),
            ({**good, 'change': ['nope/file']}, 'neither in the repository'),
            ({**good, 'change': ['../etc']}, 'inside the repository'),
            ({**good, 'change': 'src/'}, 'must be a list'),
        ]
        for spec, frag in cases:
            errs = self.v(**spec)
            self.assertEqual(len(errs), 1, (spec, errs))
            self.assertIn(frag, errs[0])


class Render(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        (self.tmp / 'docker').mkdir()
        self.addCleanup(shutil.rmtree, self.tmp, True)

    def test_escapes_run(self):
        (self.tmp / 'docker/Dockerfile').write_text(
            'FROM x AS s\nRUN echo "<script>alert(1)</script>"\n')
        out = L.render({'dockerfile': 'docker/Dockerfile', 'target': 's',
                        'note': 'hi'}, {}, self.tmp, esc, inline)
        self.assertNotIn('<script>', out)
        self.assertIn('&lt;script&gt;', out)
        self.assertNotIn('show-honest', out)
        self.assertNotIn('show-note', out)  # the framework renders the note
        self.assertNotIn('<figure', out)
        self.assertNotIn('<figcaption', out)
        self.assertIn('<p class="ly-title">', out)
        self.assertEqual(L.caption({}, {}, self.tmp),
                         "Docker's layer cache, simplified: no .dockerignore, "
                         "build args or cache mounts.")
        self.assertIn('data-show="layers"', out)

    def test_escapes_in_attributes(self):
        (self.tmp / 'docker/Dockerfile').write_text(
            'FROM x AS s\nCOPY "a\'><b" /d\n')
        out = L.render({'dockerfile': 'docker/Dockerfile', 'target': 's'},
                       {}, self.tmp, esc, inline)
        self.assertNotIn("'><b", out)

    def test_real_files(self):
        for df, tg in (('docker/Dockerfile', 'runtime'),
                       ('docker/Dockerfile', 'dev'),
                       ('docker/Dockerfile.site', 'build')):
            out = L.render({'dockerfile': df, 'target': tg}, {}, ROOT, esc,
                           inline)
            self.assertIn('class="ly-layer"', out)
            self.assertIn('ly-edge-from' if tg == 'dev' else
                          'ly-edge-copy', out)


class OneButtonPerFolder(unittest.TestCase):
    def test_src_slash_and_src_are_one_choice(self):
        import html, re
        out = L.render({'dockerfile': 'docker/Dockerfile', 'target': 'runtime', 'change': ['src/']},
                        {'id': 't'}, ROOT, html.escape, lambda t: t)
        files = re.search(r'data-files="([^"]*)"', out).group(1)
        names = [f.rstrip('/') for f in html.unescape(files).strip('[]').replace('"', '').split(',') if f]
        self.assertEqual(names.count('src'), 1, names)

if __name__ == '__main__':
    unittest.main(verbosity=1)
