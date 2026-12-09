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

"""Each rule of the pipeline kind broken once, plus what render must get right."""

import sys
import tempfile
import unittest
from html import escape
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import show_pipeline as sp  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
LESSON = {'id': 'demo'}

FIXTURE = """
name: Fixture
on:
  push:
    branches: [main]
  pull_request:
permissions:
  contents: read
jobs:
  a:
    steps:
      - run: echo a
  b:
    needs: a
    steps:
      - uses: some/action@v1
  c:
    needs: [b]
    steps:
      - name: <script>alert(1)</script>
        run: echo c
  d:
    needs: c
    if: always()
    steps:
      - run: echo d
  e:
    needs: d
    steps:
      - run: echo e
  f:
    steps:
      - run: echo f
  m:
    name: build ${{ matrix.arch }} on ${{ matrix.os }}
    strategy:
      matrix:
        os: [linux]
        include:
          - arch: amd64
          - arch: arm64
    steps:
      - run: echo m
"""


def inline(s):
    return escape(s)


class Case(unittest.TestCase):
    def setUp(self):
        self._t = tempfile.TemporaryDirectory()
        self.root = Path(self._t.name)
        (self.root / '.github/workflows').mkdir(parents=True)
        self.put('fix.yml', FIXTURE)

    def tearDown(self):
        self._t.cleanup()

    def put(self, name, text):
        (self.root / '.github/workflows' / name).write_text(text)

    def v(self, **spec):
        spec.setdefault('kind', 'pipeline')
        return sp.validate(spec, LESSON, self.root)

    def good(self, **kw):
        return self.v(workflow='.github/workflows/fix.yml', **kw)

    # -- validate: each refusal once
    def test_ok(self):
        self.assertEqual(self.good(), [])

    def test_unknown_key(self):
        self.assertTrue(any('unknown keys' in m for m in self.good(bogus=1)))

    def test_workflow_required(self):
        self.assertTrue(any('required' in m for m in self.v()))

    def test_outside_dir(self):
        (self.root / 'x.yml').write_text(FIXTURE)
        self.assertTrue(any('must be a path under' in m
                            for m in self.v(workflow='x.yml')))

    def test_missing_file(self):
        self.assertTrue(any('does not exist' in m for m in
                            self.v(workflow='.github/workflows/no.yml')))

    def test_bad_yaml(self):
        self.put('bad.yml', 'a: [unclosed\n')
        self.assertTrue(any('not valid YAML' in m for m in
                            self.v(workflow='.github/workflows/bad.yml')))

    def test_no_jobs(self):
        self.put('nj.yml', 'name: x\non: push\n')
        self.assertTrue(any('no `jobs`' in m for m in
                            self.v(workflow='.github/workflows/nj.yml')))

    def test_focus_not_a_job(self):
        self.assertTrue(any('`focus`' in m for m in self.good(focus='zzz')))

    def test_needs_unknown(self):
        self.put('n.yml', 'jobs:\n  a:\n    needs: ghost\n    steps: []\n')
        m = self.v(workflow='.github/workflows/n.yml')
        self.assertTrue(any('ghost' in x for x in m))

    def test_cycle(self):
        self.put('cy.yml', 'jobs:\n  a:\n    needs: b\n  b:\n    needs: a\n')
        self.assertTrue(any('loop' in m for m in
                            self.v(workflow='.github/workflows/cy.yml')))

    # -- reading
    def test_on_parsed_despite_boolean_key(self):
        import yaml
        wf = yaml.safe_load(FIXTURE)
        self.assertIn(True, wf)          # the trap this guards against
        self.assertEqual(sp.triggers(wf), ['push (main)', 'pull_request'])

    def test_transitive(self):
        jobs = __import__('yaml').safe_load(FIXTURE)['jobs']
        s = sp.statuses(jobs, {'a'})
        self.assertEqual(
            (s['a'], s['b'], s['c'], s['d'], s['e'], s['f']),
            ('failed', 'skipped', 'skipped', 'anyway', 'ok', 'ok'))
        s = sp.statuses(jobs, {'c'})
        self.assertEqual((s['a'], s['b'], s['d']), ('ok', 'ok', 'anyway'))
        self.assertEqual(set(sp.statuses(jobs, set()).values()), {'ok'})

    def test_levels(self):
        jobs = __import__('yaml').safe_load(FIXTURE)['jobs']
        lv = sp.levels(jobs)
        self.assertEqual((lv['a'], lv['b'], lv['c'], lv['d'], lv['e'], lv['f']),
                         (0, 1, 2, 3, 4, 0))

    # -- render
    def render(self, **kw):
        return sp.render(dict(kind='pipeline',
                              workflow='.github/workflows/fix.yml', **kw),
                         LESSON, self.root, escape, inline)

    def test_escapes_step_names(self):
        h = self.render()
        self.assertNotIn('<script>', h)
        self.assertIn('&lt;script&gt;alert(1)&lt;/script&gt;', h)

    def test_matrix_and_honest_line(self):
        h = self.render(note='A <b>note</b>', focus='b')
        self.assertIn('build amd64, arm64 on linux', h)
        self.assertIn('<details open>', h)
        self.assertIn('data-anyway="1"', h)
        self.assertIn('data-needs="a"', h)
        self.assertNotIn('show-honest', h)
        self.assertNotIn('show-note', h)  # the framework renders the note
        self.assertNotIn('<figure', h)
        self.assertNotIn('<figcaption', h)
        self.assertEqual(
            sp.caption({'workflow': '.github/workflows/fix.yml'}, LESSON,
                       self.root),
            'Drawn from .github/workflows/fix.yml at this commit. How GitHub '
            'runs needs:, modelled; not a run.')

    def test_real_ci_renders_every_job(self):
        import yaml
        rel = '.github/workflows/ci.yml'
        self.assertEqual(sp.validate({'kind': 'pipeline', 'workflow': rel,
                                      'focus': 'build-and-test'},
                                     LESSON, REPO), [])
        h = sp.render({'kind': 'pipeline', 'workflow': rel}, LESSON, REPO,
                      escape, inline)
        for jid in yaml.safe_load((REPO / rel).read_text())['jobs']:
            self.assertIn(f'data-job="{jid}"', h)
        self.assertIn('build + test (amd64, arm64)', h)
        self.assertIn('push', h)

    def test_other_real_workflows(self):
        for name in ('release', 'docker', 'hardware-deploy'):
            rel = f'.github/workflows/{name}.yml'
            self.assertEqual(sp.validate({'kind': 'pipeline', 'workflow': rel},
                                         LESSON, REPO), [], name)
            sp.render({'kind': 'pipeline', 'workflow': rel}, LESSON, REPO,
                      escape, inline)


class PinnedActions(unittest.TestCase):
    def test_a_full_commit_pin_is_shortened_and_a_tag_is_not(self):
        sha = 'actions/checkout@11d5960a326750d5838078e36cf38b85af677262'
        self.assertEqual(sp.step_label({'uses': sha}), 'actions/checkout@11d5960')
        self.assertEqual(sp.step_label({'uses': 'actions/checkout@v4'}), 'actions/checkout@v4')

if __name__ == '__main__':
    unittest.main(verbosity=1)
