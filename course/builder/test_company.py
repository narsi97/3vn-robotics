#!/usr/bin/env python3
"""
The company's pages and the shared shell (docs/company-site.md).
`make course-check` runs this.

What it holds: every state a chip can show has a word and a shape, not
a colour alone; every offer is dated; the chess player's figures are
counted from its records, and the ones written down (CHESS_CONFIRMED, the
guide for businesses, the brief) are what those records say; the guide is
read under Solutions; the shell styles nothing outside its own header,
footer and chips, so a screen that is not the site's (the chess app, the
fleet view, the robot dashboard) can load it; and every token the site
names is one the vendored tokens define.
"""

import pathlib
import re
import shutil
import sys
import tempfile
import unittest

import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import build_site as bs  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[2]
ISO_DAY = re.compile(r'^\d{4}-\d{2}-\d{2}$')

#: The chess player's records over the days CHESS_CONFIRMED names. A move
#: the arm makes later changes the pages, which count, and not the figures
#: written down with those days beside them.
CONFIRMED_DAYS = [path for path in sorted((ROOT / 'datasets' / 'trials').glob('chess-*.yaml'))
                  if bs.CHESS_CONFIRMED['first'] <= path.name[len('chess-'):][:10]
                  <= bs.CHESS_CONFIRMED['last']]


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


class SeasonsInTheMap(unittest.TestCase):
    """The course map's side of SEASONS: all of them, the stages in the first."""

    VIEW = [{'id': 'environment', 'number': 1, 'title': 'Development environment',
             'project': {'title': 'A project'},
             'lessons': [{'id': 'one', 'title': 'Lesson one', 'position': 1}]}]

    def folds(self):
        html = bs.seasons_nav(self.VIEW, 'lesson-one.html')
        return re.split(r'(?=<details class="season")', html)[1:]

    def test_every_season_is_there_in_order(self):
        folds = self.folds()
        self.assertEqual(len(folds), len(bs.SEASONS))
        for fold, (season, robot, *_) in zip(folds, bs.SEASONS):
            self.assertIn(season, fold)
            self.assertIn(bs.esc(robot), fold)

    def test_the_stages_are_in_season_1_and_only_it_starts_open(self):
        first, *later = self.folds()
        self.assertTrue(first.startswith('<details class="season" open>'))
        self.assertIn('href="lesson-one.html" aria-current="page"', first)
        for fold in later:
            self.assertTrue(fold.startswith('<details class="season">'))
            self.assertNotIn('Development environment', fold)

    def test_a_season_with_a_page_links_to_it_from_the_course_folder(self):
        for fold, (_, _, _, _, page, _) in list(zip(self.folds(), bs.SEASONS))[1:]:
            self.assertEqual(f'href="../{page}"' in fold, bool(page))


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
                        outcome='done', cycle_s=46.9, plan=[{'piece': 'pawn', 'to': 'e5'}])
            # The log wrote done, and a person saw it fail: a try, not a move done.
            self.record(trials, 'chess-2026-12-21_173629.yaml', date='2026-12-21',
                        outcome='done', cycle_s=9.9, plan=[{'piece': 'pawn', 'to': 'b5'}],
                        note='the user saw it fail: the pawn flew out. Done by the log only.')
            # The jaw lined up by a person, at the second time down.
            self.record(trials, 'chess-2026-12-22_114900.yaml', date='2026-12-22',
                        outcome='done', cycle_s=88.6, plan=[{'piece': 'knight', 'to': 'f6'}],
                        steps=[{'by_hand': {'above': {'moves': []}},
                                'again': [{'by_hand': {'above': {'moves': [['a', 5.0]]}}}]}])
            # A pawn takes a pawn: two pieces carried, so not a single pawn move. A person was
            # asked whether the jaw was right, and it was: no help.
            self.record(trials, 'chess-2026-12-22_120000.yaml', date='2026-12-22',
                        outcome='done', cycle_s=100.5,
                        plan=[{'piece': 'pawn', 'to': 'off the board'},
                              {'piece': 'pawn', 'to': 'd4'}],
                        steps=[{'by_hand': {'above': {'moves': []}}}, {}])
            # Not a move tried: no outcome. And not a chess record at all.
            self.record(trials, 'chess-2026-12-22_130000.yaml', date='2026-12-22',
                        plan=[{'piece': 'pawn'}])
            self.record(trials, 'pick-2026-12-13_040324.yaml', outcome='done', cycle_s=1)
            facts = bs.chess_facts(root)
        self.assertEqual(facts, {'tried': 5, 'done': 3, 'pawns': 1,
                                 'kinds': [('single pawn move', 1), ('knight move', 1),
                                           ('capture of a pawn by a pawn', 1)],
                                 'helped': 1, 'first': '2026-12-21', 'last': '2026-12-22',
                                 'median_s': 89})

    def test_the_moves_done_in_words(self):
        for kinds, words in (
                ([], 'no move'),
                ([('single pawn move', 13)], '13 single pawn moves'),
                ([('king move', 2), ('capture of a pawn by a king', 1)],
                 '2 king moves and 1 capture of a pawn by a king'),
                ([('single pawn move', 28), ('king move', 13), ('capture of a pawn by a pawn', 5)],
                 '28 single pawn moves, 13 king moves and 5 captures of a pawn by a pawn')):
            self.assertEqual(bs.chess_kinds({'kinds': kinds}), words)

    def test_robot_apps_names_what_was_moved_and_the_help(self):
        meta = {'id': 'a-course', 'robot': {'name': 'SO-101'}}
        facts = {**bs.CHESS_CONFIRMED, 'tried': 9, 'done': 4, 'helped': 1,
                 'kinds': [('king move', 3), ('single pawn move', 1)]}
        html = bs.apps_html(meta, facts, {}, '../')
        self.assertIn('it has finished 3 king moves and 1 single pawn move, and it has not played '
                      'a full game.', html)
        self.assertIn('In 1 of the 4 done, a person first used', html)
        self.assertIn('The other 5 failed, or were stopped', html)
        alone = bs.apps_html(meta, {**facts, 'helped': 0}, {}, '../')
        self.assertNotIn('a person first used', alone)

    def test_the_confirmed_figures_where_there_are_no_records(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(bs.chess_facts(pathlib.Path(tmp)), bs.CHESS_CONFIRMED)

    def test_the_confirmed_figures_add_up(self):
        facts = bs.CHESS_CONFIRMED
        self.assertEqual(sum(n for _, n in facts['kinds']), facts['done'])
        self.assertEqual(dict(facts['kinds'])['single pawn move'], facts['pawns'])
        self.assertLessEqual(facts['helped'], facts['done'])
        self.assertLessEqual(facts['done'], facts['tried'])
        self.assertLessEqual(facts['first'], facts['last'])

    def test_the_confirmed_figures_are_what_the_records_say(self):
        self.assertTrue(CONFIRMED_DAYS)
        with tempfile.TemporaryDirectory() as tmp:
            trials = pathlib.Path(tmp) / 'datasets' / 'trials'
            trials.mkdir(parents=True)
            for path in CONFIRMED_DAYS:
                shutil.copy(path, trials)
            self.assertEqual(bs.chess_facts(pathlib.Path(tmp)), bs.CHESS_CONFIRMED)


class Guide(unittest.TestCase):
    """The guide for businesses: written by hand, so its figures are held here."""

    def setUp(self):
        text = (ROOT / 'docs' / bs.GUIDE).read_text()
        self.text = ' '.join(re.sub(r'^> ?', '', text, flags=re.M).split())

    def test_it_quotes_the_chess_figures(self):
        facts = bs.CHESS_CONFIRMED
        done = [record for record in map(yaml.safe_load, (p.read_text() for p in CONFIRMED_DAYS))
                if bs.chess_done(record)]
        slowest = round(max(record['cycle_s'] for record in done))
        alone = sum(sum(c.isalpha() for c in record['position_before'].split()[0]) == 1
                    for record in done)
        self.assertEqual({step['piece'] for record in done for step in record['plan']},
                         {'pawn', 'king'})
        for quote in (
                f'From {facts["first"]} to {facts["last"]} the arm finished {facts["done"]} of the '
                f'{facts["tried"]} chess moves it tried: {bs.chess_kinds(facts)}.',
                f'a median of {facts["median_s"]} seconds',
                f'the arm finished only {facts["done"]} of the {facts["tried"]} chess moves',
                f'every move tried, {facts["first"]} to {facts["last"]} | {facts["done"]} of '
                f'{facts["tried"]} |',
                f'| {facts["median_s"]} s and {slowest} s |',
                f'who in {facts["helped"]} of the {facts["done"]} first used the app\'s buttons',
                'The arm carried only pawns and a king',
                f'in {alone} of the {facts["done"]} a single pawn was the only piece on the board',
                f'The other {facts["tried"] - facts["done"]} tries failed, or were stopped'):
            self.assertIn(quote, self.text)

    def test_it_says_what_the_front_page_says_of_the_trained_model(self):
        day, _, line, _ = next(row for row in bs.ARM_STATUS if '(ACT)' in row[2])
        runs = re.search(r'\d+ of \d+ runs', line).group(0)
        self.assertRegex(self.text, rf'\(ACT\)\.\*\* On {day} [^.]* {runs}\.')

    def test_it_says_what_they_are_not(self):
        self.assertIn('The chess figures are for chess moves, not for a customer', self.text)
        self.assertIn('still to come', self.text)

    def test_it_is_read_under_solutions_at_its_old_address(self):
        docs = ROOT / 'docs'
        groups = bs.reference_groups(docs, {p.name for p in docs.glob('*.md')})
        listed = {name for _, items in groups for name, _ in items}
        self.assertIn('so101.md', listed)
        self.assertNotIn(bs.GUIDE, listed)
        self.assertEqual(bs.doc_page(bs.GUIDE), 'for-small-businesses.html')
        self.assertEqual(bs.doc_label(bs.GUIDE), bs.GUIDE_LABEL)
        self.assertEqual(bs.guide_frame('').count('href="solutions/index.html"'), 2)
        self.assertIn('href="solutions/index.html"', bs.guide_nav(''))


class Brief(unittest.TestCase):
    """docs/company-site.md says where every claim comes from: its chess figures, held here."""

    def test_it_quotes_the_chess_figures(self):
        facts = bs.CHESS_CONFIRMED
        text = ' '.join((ROOT / 'docs' / 'company-site.md').read_text().split())
        lost = [path.name for path in CONFIRMED_DAYS
                if (record := yaml.safe_load(path.read_text()))['outcome'] == 'done'
                and not bs.chess_done(record)]
        for quote in (
                f'(up to {facts["last"]}: {bs.chess_kinds(facts)}), in how many of them a person '
                f'lined the jaw up first ({facts["helped"]})',
                f'| {facts["done"]} of {facts["tried"]} moves done on the real arm, '
                f'{facts["first"]} to {facts["last"]}, median {facts["median_s"]} s per move '
                'done |',
                f'The other {facts["tried"] - facts["done"]} failed, or were stopped',
                f'(one, `{lost[0]}`)',
                f'| The moves done: {bs.chess_kinds(facts)} (',
                f'| In {facts["helped"]} of the moves done a person first used'):
            self.assertIn(quote, text)
        self.assertEqual(len(lost), 1)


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
