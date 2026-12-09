#!/usr/bin/env python3
"""
Topic families: every one is readable, and a topic without one is refused.
`make course-check` runs this.

The colours are read out of the CSS build_site.py really emits, not copied
here, so changing an accent cannot skip the contrast check. 4.5:1 is the
WCAG AA ratio for body text, which is how the accent is used (links,
numbers, terms).
"""

import pathlib
import re
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import build_site as bs  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parent.parent
MIN_RATIO = 4.5


def luminance(hex_colour):
    h = hex_colour.lstrip('#')
    rgb = [int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    lin = [c / 12.92 if c <= 0.03928 else ((c + 0.055) / 1.055) ** 2.4 for c in rgb]
    return 0.2126 * lin[0] + 0.7152 * lin[1] + 0.0722 * lin[2]


def contrast(a, b):
    hi, lo = sorted((luminance(a), luminance(b)), reverse=True)
    return (hi + 0.05) / (lo + 0.05)


def var(block, name):
    m = re.search(rf'--{name}:\s*(#[0-9a-fA-F]{{6}})', block)
    assert m, f'--{name} not found'
    return m.group(1)


LIGHT_BLOCK = re.search(r':root \{(.*?)\n\}', bs.STYLE, re.S).group(1)
THEMES = {'light': LIGHT_BLOCK, 'dark': bs.DARK}
SURFACES = ('bg', 'panel', 'sunken')


def family_accents(theme):
    """{family: (accent, violet)} as the emitted CSS sets them for a theme."""
    css = bs.family_style()
    if theme == 'dark':
        css = css.split('@media', 1)[1]
    else:
        css = css.split('@media', 1)[0]
    found = re.findall(r'body\[data-family="(\w+)"\] \{ --accent: (#\w+); --violet: (#\w+); \}', css)
    return {name: (a, v) for name, a, v in found}


class Contrast(unittest.TestCase):
    def test_every_family_is_styled_in_both_themes(self):
        families = bs.load_families(ROOT)
        for theme in THEMES:
            self.assertEqual(set(family_accents(theme)), set(families), theme)

    def test_accents_are_readable(self):
        for theme, block in THEMES.items():
            for family, colours in family_accents(theme).items():
                for colour in colours:
                    for surface in SURFACES:
                        ratio = contrast(colour, var(block, surface))
                        self.assertGreaterEqual(
                            ratio, MIN_RATIO,
                            f'{family} {colour} on --{surface} ({theme}) is {ratio:.2f}:1')

    def test_default_look_is_unchanged(self):
        # Pages with no family take no override: the default accent and
        # violet must still be the :root ones, readable on their own.
        for theme, block in THEMES.items():
            for name in ('accent', 'violet'):
                for surface in SURFACES:
                    self.assertGreaterEqual(contrast(var(block, name), var(block, surface)),
                                            MIN_RATIO, f'{name} on {surface} ({theme})')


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
