#!/usr/bin/env python3
"""
The company's pages and the shared shell (docs/company-site.md).
`make course-check` runs this.

What it holds: every state a chip can show has a word and a shape, not
a colour alone; every offer is dated; the chess player's figures are
counted from its records, or are the ones the user confirmed; the shell
styles nothing outside its own header, footer and chips, so a screen that
is not the site's (the chess app, the fleet view, the robot dashboard)
can load it; and every token the site names is one the vendored tokens
define.
"""

import pathlib
import re
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import build_site as bs  # noqa: E402

ISO_DAY = re.compile(r'^\d{4}-\d{2}-\d{2}$')


class Chips(unittest.TestCase):
    def test_every_state_has_a_word_a_shape_and_a_date(self):
        for state, (word, says, shape) in bs.STATES.items():
            html = bs.chip(state, '2026-12-22')
            self.assertIn(f'data-state="{state}"', html)
            self.assertIn(word, html, state)
            self.assertIn('<svg', html, state)
            self.assertIn('<time datetime="2026-12-22">2026-12-22</time>', html, state)
            self.assertTrue(says, state)

    def test_every_offer_is_dated_and_in_a_known_state(self):
        for door, offers in bs.OFFERS.items():
            self.assertTrue(offers, door)
            for state, day, name, page, line in offers:
                self.assertIn(state, bs.STATES, (door, name))
                self.assertRegex(day, ISO_DAY, (door, name))
                self.assertTrue(name, door)
                if page:
                    self.assertRegex(page, r'\.html(#[\w-]+)?$', (door, name))

    def test_every_door_has_an_offer_and_a_page(self):
        doors = {key for key, _, href in bs.DOORS if href}
        self.assertEqual(doors, set(bs.OFFERS))
        for door in doors:
            self.assertIn(f'{door}/index.html', bs.HEADS)


class ChessFacts(unittest.TestCase):
    def record(self, folder, name, **fields):
        lines = [f'{key}: {value!r}' if isinstance(value, str) else f'{key}: {value}'
                 for key, value in fields.items()]
        (folder / name).write_text('\n'.join(lines) + '\n')

    def test_counted_from_the_records_when_they_are_here(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = pathlib.Path(tmp)
            trials = root / 'datasets' / 'trials'
            trials.mkdir(parents=True)
            self.record(trials, 'chess-2026-12-21_130539.yaml', date='2026-12-21',
                        outcome='stopped: camera 0 opened but gave no picture')
            self.record(trials, 'chess-2026-12-21_134347.yaml', date='2026-12-21',
                        outcome='done', cycle_s=46.9)
            self.record(trials, 'chess-2026-12-22_114900.yaml', date='2026-12-22',
                        outcome='done', cycle_s=88.6)
            self.record(trials, 'chess-2026-12-22_120000.yaml', date='2026-12-22',
                        outcome='done', cycle_s=100.5)
            # Not a move tried: no outcome. And not a chess record at all.
            self.record(trials, 'chess-2026-12-22_130000.yaml', date='2026-12-22')
            self.record(trials, 'pick-2026-12-13_040324.yaml', outcome='done', cycle_s=1)
            facts = bs.chess_facts(root)
        self.assertEqual(facts, {'tried': 4, 'done': 3, 'first': '2026-12-21',
                                 'last': '2026-12-22', 'median_s': 89})

    def test_the_confirmed_figures_until_then(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(bs.chess_facts(pathlib.Path(tmp)), bs.CHESS_CONFIRMED)

    def test_the_confirmed_figures_add_up(self):
        facts = bs.CHESS_CONFIRMED
        self.assertLessEqual(facts['done'], facts['tried'])
        self.assertLessEqual(facts['first'], facts['last'])


class Shell(unittest.TestCase):
    #: What the shell may style: its own header, footer and chips, and the
    #: page-wide pieces they need (the hidden-text class, the mark's dot,
    #: the menu checkbox, the switch shown once theme.js ran).
    OWN = ('header.site', 'footer.site', '.vh', '.mark-dot', '.state-chip',
           ':root[data-theme] header.site', '#menu')

    def selectors(self, css):
        css = re.sub(r'/\*.*?\*/', '', css, flags=re.S)
        css = re.sub(r'@media[^{]*\{', '', css)
        for group in re.findall(r'([^{}]+)\{', css):
            for selector in group.split(','):
                selector = selector.strip()
                if selector:
                    yield selector

    def test_the_shell_styles_only_its_own_parts(self):
        found = list(self.selectors(bs.SHELL_CSS))
        self.assertGreater(len(found), 20)
        for selector in found:
            self.assertTrue(selector.startswith(self.OWN), selector)

    def test_every_token_named_is_defined(self):
        tokens = set(re.findall(r'--3vn-([a-z0-9-]+):', bs.TOKENS_CSS.read_text()))
        used = set()
        for css in (bs.SHELL_CSS, bs.STYLE, bs.family_style(), bs.build_assembly.STYLE):
            used |= set(re.findall(r'var\(--3vn-([a-z0-9-]+)\)', css))
        self.assertTrue(used)
        self.assertEqual(used - tokens, set())

    def test_both_looks_are_vendored(self):
        text = bs.TOKENS_CSS.read_text()
        self.assertIn('[data-look="light"]', text)
        self.assertIn('[data-look="dark"]', text)
        self.assertIn(':root:not([data-look])', text)
        self.assertRegex(text.splitlines()[0], r'Vendored from 3vn-design .* at [0-9a-f]{7}')

    def test_the_doors_mark_the_page_it_is_under(self):
        html = bs.doors_html('apps', '../', 'a-course')
        self.assertEqual(html.count('aria-current'), 1)
        self.assertIn('<a href="../apps/index.html" aria-current="true">Robot apps</a>', html)
        self.assertIn('href="../a-course/lab.html"', html)
        self.assertIn('data-tab="learn"', html)
        self.assertNotIn('aria-current', bs.doors_html(None, '', 'a-course'))

    def test_every_listed_company_page_says_where_it_is(self):
        for name in bs.HEADS:
            head = bs.head_meta(name, preview=False)
            url = bs.SITE_URL + name[:-len('index.html')]
            self.assertIn(f'<link rel="canonical" href="{url}">', head)
            self.assertIn(f'<meta property="og:url" content="{url}">', head)
            self.assertNotIn('og:image', head)
            self.assertIn('og:image', bs.head_meta(name, preview=True))


if __name__ == '__main__':
    unittest.main()
