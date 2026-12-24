#!/usr/bin/env python3
"""
A lab task has to be one a reader can finish by doing what it says.
`make lab-test` runs this over every lesson and every test in
course/traces.yaml.
"""

import pathlib
import re
import unittest

import yaml

COURSE = pathlib.Path(__file__).resolve().parent.parent / 'course'

#: How a task says which of a joint's two limits it means: by name, by its
#: angle, by the key or the way to turn, or as the other end from the last
#: task's.
WHICH_END = re.compile(
    r'\d|\b(upper|lower|top|bottom|positive|negative|open|other)\b', re.IGNORECASE)


def limit_tasks(node):
    """Yield (what the reader is told, which limit passes), wherever it is."""
    if isinstance(node, dict):
        check = node.get('check')
        if isinstance(check, dict) and 'at' in check:
            told = ' '.join(str(node[k]) for k in ('do', 'hint', 'note') if k in node)
            yield told, check['at']
        node = list(node.values())
    if isinstance(node, list):
        for item in node:
            yield from limit_tasks(item)


class WhichEnd(unittest.TestCase):
    def test_a_task_that_passes_at_one_limit_says_which(self):
        # "Bend the elbow as far as it goes one way" passed at one end only:
        # the other way did what it said, and nothing happened.
        seen = 0
        for path in sorted([*COURSE.glob('*.yaml'), *COURSE.glob('video-script/*.yaml')]):
            for told, end in limit_tasks(yaml.safe_load(path.read_text())):
                seen += 1
                with self.subTest(file=path.name, passes_at=end):
                    self.assertRegex(told, WHICH_END)
        self.assertGreater(seen, 0)


if __name__ == '__main__':
    unittest.main()
