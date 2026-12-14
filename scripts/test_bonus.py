#!/usr/bin/env python3
"""
Bonus levels and bonus stories: slots stay put, stories validate.
`make course-check` runs this.
"""

import pathlib
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import build_site as bs  # noqa: E402

try:
    import markdown  # noqa: F401  (course-check's image has only pyyaml)
    HAVE_MARKDOWN = True
except ImportError:
    HAVE_MARKDOWN = False

STORY = {'title': 'The arm that stopped short', 'summary': 'It stopped short.',
         'body': 'What happened.',
         'data': {'columns': ['Joint', 'P', 'Short (deg)'],
                  'rows': [['shoulder_lift', 16, 5.8], ['shoulder_lift', 32, 2.9]],
                  'bar': 'Short (deg)'}}


class Levels(unittest.TestCase):
    def test_slots_are_fixed_per_kind(self):
        # Gaining a kind never moves another kind's slot: progress is
        # stored by slot, so a cleared level stays cleared.
        few = bs.bonus_levels({'quiz': [{'q': 'q', 'a': 'a'}]})
        more = bs.bonus_levels({'pitfalls': [{}], 'quiz': [{'q': 'q', 'a': 'a'}],
                                'stories': [STORY]})
        slot = {lv['kind']: lv['slot'] for lv in more}
        self.assertEqual(few[0]['slot'], slot['quiz'])
        self.assertEqual(slot['story'], bs.STORY_SLOT)
        self.assertEqual(more[0]['kind'], 'story')  # stories lead
        self.assertTrue(all(lv['slot'] < bs.STORY_SLOT for lv in more if lv['kind'] != 'story'))

    def test_planned_lesson_has_no_levels(self):
        self.assertEqual(bs.bonus_levels({'status': 'planned', 'quiz': [{}]}), [])

    def test_slots_fit_the_learner_service(self):
        # vps/learner keeps task numbers 0..63.
        self.assertLessEqual(bs.STORY_SLOT + bs.MAX_STORIES, 64)


class Stories(unittest.TestCase):
    def check(self, stories):
        with tempfile.TemporaryDirectory() as tmp:
            return bs.check_stories('x', {'stories': stories}, pathlib.Path(tmp))

    def test_a_good_story_passes(self):
        self.assertEqual(self.check([STORY]), [])

    def test_missing_fields_and_bad_data(self):
        errors = self.check([{'title': 't', 'data': {'columns': ['a'], 'rows': [[1, 2]]},
                              'source': 'nowhere.yaml', 'colour': 'red'}])
        text = '\n'.join(errors)
        for word in ('`summary`', '`body`', 'one per column', 'nowhere.yaml', 'colour'):
            self.assertIn(word, text)

    @unittest.skipUnless(HAVE_MARKDOWN, 'rendering needs markdown')
    def test_renders_bars_and_cleared_button(self):
        level = bs.bonus_levels({'stories': [STORY]})[0]
        html = bs.story_html(STORY, level)
        self.assertIn('class="bar"', html)
        self.assertIn(f'data-slot="{bs.STORY_SLOT}"', html)
        self.assertIn(f'id="{level["anchor"]}"', html)


if __name__ == '__main__':
    unittest.main()
