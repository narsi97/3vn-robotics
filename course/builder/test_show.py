#!/usr/bin/env python3
"""
`show:` must refuse a bad field. `make course-check` runs this (and every
other course/builder/test_show*.py) after checking the real course.

Each case breaks one rule of the framework or of the terminal kind and
expects the refusal, so a rule cannot be loosened without a test saying so.
"""

import pathlib
import unittest

import build_show as bs
import show_terminal

ROOT = pathlib.Path(__file__).resolve().parents[2]
STEPS = [{'do': 'one', 'run': 'make a', 'expect': 'ok'},
         {'do': 'two', 'run': 'make b\nmake c'}]


def lesson(**show):
    return {'id': 'x', 'steps': [dict(s) for s in STEPS], 'show': show}


def problems(**show):
    return bs.validate_show('lesson x', lesson(**show), ROOT)


class Framework(unittest.TestCase):
    def refused(self, errors, *words):
        self.assertTrue(errors, 'expected a refusal')
        for word in words:
            self.assertIn(word, '\n'.join(errors))

    def test_no_show_is_fine(self):
        self.assertEqual(bs.validate_show('l', {'id': 'x'}, ROOT), [])

    def test_robot_is_fine(self):
        self.assertEqual(problems(kind='robot'), [])

    def test_robot_takes_no_keys(self):
        self.refused(problems(kind='robot', note='x'), 'no keys')

    def test_show_must_be_a_mapping(self):
        self.refused(bs.validate_show('l', {'show': 'terminal'}, ROOT), 'mapping')

    def test_unknown_kind(self):
        self.refused(problems(kind='hologram'), 'not one of')

    def test_missing_kind(self):
        self.refused(problems(note='x'), 'not one of')

    def test_kind_not_built(self):
        # The registry names it; the module does not exist (yet).
        saved = bs.KINDS
        bs.KINDS = saved + ('nosuchkind',)
        try:
            self.refused(problems(kind='nosuchkind'), 'not built')
        finally:
            bs.KINDS = saved

    def test_unknown_key(self):
        self.refused(problems(kind='terminal', colour='red'), 'unknown key', 'colour')

    def test_planned_lesson_only_robot(self):
        planned = lesson(kind='terminal') | {'planned': 'waiting'}
        self.refused(bs.validate_show('l', planned, ROOT), 'planned')
        planned['show'] = {'kind': 'robot'}
        self.assertEqual(bs.validate_show('l', planned, ROOT), [])

    def test_path_outside_allowed_roots(self):
        self.refused(bs.check_path('w', 'course/builder/build_site.py', ROOT), 'must be under')

    def test_path_with_dotdot(self):
        self.refused(bs.check_path('w', 'docker/../Makefile', ROOT), '..')

    def test_absolute_path(self):
        self.refused(bs.check_path('w', '/etc/passwd', ROOT), 'inside the repository')

    def test_missing_file(self):
        self.refused(bs.check_path('w', 'docker/nope.txt', ROOT), 'does not exist')

    def test_a_named_path_need_not_exist(self):
        # A layers `change` path is checked against the Dockerfile instead:
        # the site image does not carry it.
        self.assertEqual(bs.check_path('w', 'docker/nope.txt', ROOT, must_exist=False), [])

    def test_real_file_passes(self):
        self.assertEqual(bs.check_path('w', 'docker/Dockerfile.site', ROOT), [])

    def test_file_keys_are_checked_for_every_kind(self):
        self.refused(problems(kind='terminal', workflow='x.yml'), 'workflow')

    def test_change_must_be_a_list(self):
        self.refused(problems(kind='terminal', change='src/'), 'unknown key')


class Terminal(unittest.TestCase):
    def test_valid(self):
        self.assertEqual(problems(kind='terminal'), [])

    def test_needs_two_steps_with_run(self):
        one = lesson(kind='terminal')
        one['steps'][1].pop('run')
        errors = bs.validate_show('l', one, ROOT)
        self.assertTrue(errors and 'two steps' in errors[0])

    def test_no_steps(self):
        self.assertTrue(bs.validate_show('l', {'show': {'kind': 'terminal'}}, ROOT))

    def render(self, les):
        import html
        return bs.render_show(les, ROOT, lambda t: html.escape(str(t), quote=True),
                              lambda t: html.escape(str(t)))

    def test_escapes_run_and_expect(self):
        les = lesson(kind='terminal')
        les['steps'][0]['run'] = 'echo "<script>alert(1)</script>"'
        les['steps'][0]['expect'] = '<b>hi</b> & more'
        out, style, script = self.render(les)
        self.assertNotIn('<script>', out)
        self.assertNotIn('<b>hi', out)
        self.assertIn('&lt;script&gt;', out)
        self.assertEqual(script, 'show/terminal.js')

    def test_every_step_is_in_the_html_and_has_its_line(self):
        out, _, _ = self.render(lesson(kind='terminal'))
        for text in ('make a', 'make b', 'make c', 'ok'):
            self.assertIn(text, out)
        self.assertIn('class="show show-terminal"', out)
        self.assertIn('not a recording', out)

    def test_script_exists(self):
        self.assertTrue((pathlib.Path(__file__).parent / show_terminal.SCRIPT).exists())


if __name__ == '__main__':
    unittest.main()
