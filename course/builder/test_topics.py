#!/usr/bin/env python3
"""
Topic families: every one is readable, and a topic without one is refused.
`make course-check` runs this.

The colours are read out of the tokens the site really loads (the
vendored course/builder/vendor/3vn-design/tokens.css, which shell.css starts
with), not copied here, so changing an accent cannot skip the contrast
check. 3vn-design's own gate measures the same pairs before a value can
be vendored; this holds the copy in this repository to it. 4.5:1 is the
WCAG AA ratio for body text, which is how the accent is used (links,
numbers, terms).
"""

import pathlib
import re
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import build_site as bs  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[2]
MIN_RATIO = 4.5

LOOKS = bs.token_looks()
#: The page (--bg), a card (--panel) and the sunken well (--sunken).
SURFACES = ('background', 'surface', 'surface-alt')


def luminance(hex_colour):
    h = hex_colour.strip().lstrip('#')
    rgb = [int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    lin = [c / 12.92 if c <= 0.03928 else ((c + 0.055) / 1.055) ** 2.4 for c in rgb]
    return 0.2126 * lin[0] + 0.7152 * lin[1] + 0.0722 * lin[2]


def contrast(a, b):
    hi, lo = sorted((luminance(a), luminance(b)), reverse=True)
    return (hi + 0.05) / (lo + 0.05)


def family_rules():
    """{family: (accent's token, violet's token)} as the emitted CSS sets them."""
    found = re.findall(r'body\[data-family="(\w+)"\] \{ --accent: var\(--3vn-([a-z0-9-]+)\); '
                       r'--violet: var\(--3vn-([a-z0-9-]+)\); \}', bs.family_style())
    return {name: (accent, violet) for name, accent, violet in found}


def short_name(name):
    """The token a short name in the site's STYLE reads, e.g. 'accent' -> 'link'."""
    m = re.search(rf'--{name}: var\(--3vn-([a-z0-9-]+)\)', bs.STYLE)
    assert m, f'--{name} does not read a token'
    return m.group(1)


class Contrast(unittest.TestCase):
    def test_both_looks_are_vendored(self):
        for look in ('light', 'dark'):
            for surface in SURFACES:
                self.assertRegex(LOOKS[look].get(surface, ''), r'^#[0-9a-f]{6}$',
                                 f'{surface} ({look})')

    def test_every_family_is_styled(self):
        self.assertEqual(set(family_rules()), set(bs.load_families(ROOT)))

    def test_accents_are_readable(self):
        for look, values in LOOKS.items():
            for family, tokens in family_rules().items():
                for token in tokens:
                    for surface in SURFACES:
                        ratio = contrast(values[token], values[surface])
                        self.assertGreaterEqual(
                            ratio, MIN_RATIO,
                            f'{family} ({token}) on {surface} ({look}) is {ratio:.2f}:1')

    def test_default_look_is_readable(self):
        # Pages with no family take no override: the default accent and
        # violet are the tokens STYLE's short names read.
        for look, values in LOOKS.items():
            for name in ('accent', 'violet'):
                token = short_name(name)
                for surface in SURFACES:
                    self.assertGreaterEqual(contrast(values[token], values[surface]),
                                            MIN_RATIO, f'{name} ({token}) on {surface} ({look})')

    def test_the_site_names_no_colour_of_its_own(self):
        # Every colour in STYLE comes from the tokens. What stays literal
        # is never themed (DESIGN.md rule 13): the 3VN mark's own three
        # colours, the code panes' syntax colours, and the mask that
        # fades the hero's grid.
        allowed = ('--thread: linear-gradient(90deg, #2563eb, #7c3aed 50%, #14b8a6)',
                   '#000 25%', '#fff)', '#7dd3fc')
        for line in bs.STYLE.splitlines():
            for colour in re.findall(r'#[0-9a-fA-F]{3,8}\b[^;]*', line):
                self.assertTrue(any(ok in line for ok in allowed), line.strip())


class Validation(unittest.TestCase):
    def setUp(self):
        self.families = {'ai': {'name': 'AI', 'accent': 'violet', 'meaning': 'x'}}
        self.tag = {'slug': 'ai', 'label': 'AI', 'description': 'd', 'family': 'ai'}

    def errors(self, tag, families):
        # Through the real validate, with a stub stage; the problems that
        # stub causes (no lessons, so the tag is "unused") are not the
        # ones under test.
        return [e for e in bs.validate([{'id': 'x'}], ROOT, [tag], None, families)
                if ('family' in e or 'families' in e) ]

    def test_good_tag_passes(self):
        self.assertEqual(self.errors(self.tag, self.families), [])

    def test_tag_without_family_is_refused(self):
        tag = {k: v for k, v in self.tag.items() if k != 'family'}
        errs = self.errors(tag, self.families)
        self.assertTrue(any('family' in e and 'tag ai' in e for e in errs), errs)

    def test_unknown_family_is_refused(self):
        errs = self.errors(dict(self.tag, family='purple'), self.families)
        self.assertTrue(any("'purple' is not one of" in e for e in errs), errs)

    def test_missing_families_section_is_refused(self):
        errs = self.errors(self.tag, None)
        self.assertTrue(any('no `families:`' in e for e in errs), errs)

    def test_the_real_course_tags_all_have_families(self):
        families = bs.load_families(ROOT)
        for tag in bs.load_tags(ROOT):
            self.assertIn(tag.get('family'), families, tag['slug'])


if __name__ == '__main__':
    unittest.main()
