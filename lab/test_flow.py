#!/usr/bin/env python3
"""
The build-up page's steps (course/flow.yaml) must refuse a bad field, and
the page must carry what it claims. `make course-check` runs this.

Each case breaks ONE rule and expects its refusal, so a rule cannot be
loosened without a test saying so. The refinement path is checked at both
ends: tau = 0 is the noise, tau = 1 is the plan, in ten steps of 0.1.
"""

import copy
import pathlib
import unittest

import build_flow as bf

ROOT = pathlib.Path(__file__).resolve().parent.parent
GOOD = {
    'sources': {'p': {'title': 'A paper', 'url': 'https://example.org/p'}},
    'steps': [
        {'say': 'If you do one,', 'get': 'a thing', 'tag': 'real',
         'picture': 'targets', 'cite': None},
        {'say': 'If you do two,', 'get': 'a chunk', 'tag': 'modelled',
         'picture': 'chunk', 'cite': {'source': 'p', 'section': 'IV'}},
    ],
}
esc = lambda s: str(s).replace('&', '&amp;').replace('<', '&lt;')  # noqa: E731


def broken(mutate):
    flow = copy.deepcopy(GOOD)
    mutate(flow)
    return bf.validate(flow)


class Validation(unittest.TestCase):
    def refused(self, errors, *words):
        self.assertTrue(errors, 'expected a refusal')
        for word in words:
            self.assertIn(word, '\n'.join(errors))

    def test_good_passes(self):
        self.assertEqual(bf.validate(GOOD), [])

    def test_the_real_file_passes(self):
        flow = bf.load(ROOT)
        self.assertIsNotNone(flow)
        self.assertEqual(bf.validate(flow), [])
        self.assertEqual(len(flow['steps']), 13)

    def test_not_a_mapping(self):
        self.refused(bf.validate(['x']), 'mapping')

    def test_unknown_top_key(self):
        self.refused(broken(lambda f: f.update(extra=1)), 'unknown key', 'extra')

    def test_no_sources(self):
        self.refused(broken(lambda f: f.update(sources={})), 'sources')

    def test_source_without_url(self):
        self.refused(broken(lambda f: f['sources']['p'].pop('url')), 'needs a url')

    def test_source_url_not_https(self):
        self.refused(broken(lambda f: f['sources']['p'].update(url='http://x.org')), 'https')

    def test_no_steps(self):
        self.refused(broken(lambda f: f.update(steps=[])), 'steps')

    def test_step_missing_a_field(self):
        self.refused(broken(lambda f: f['steps'][0].pop('get')), 'missing get')

    def test_step_unknown_field(self):
        self.refused(broken(lambda f: f['steps'][0].update(extra=1)), 'unknown key')

    def test_say_must_be_an_if_sentence_ending_in_a_comma(self):
        self.refused(broken(lambda f: f['steps'][0].update(say='You do one.')), 'ends in a comma')

    def test_say_empty(self):
        self.refused(broken(lambda f: f['steps'][0].update(say='')), 'say must be')

    def test_get_empty(self):
        self.refused(broken(lambda f: f['steps'][0].update(get=' ')), 'get must be')

    def test_tag_not_in_the_list(self):
        self.refused(broken(lambda f: f['steps'][0].update(tag='true')), 'tag')

    def test_picture_not_in_the_list(self):
        self.refused(broken(lambda f: f['steps'][0].update(picture='cat')), 'picture')

    def test_an_illustration_cannot_be_tagged_real(self):
        self.refused(broken(lambda f: f['steps'][1].update(picture='noise')),
                     'may be tagged', 'illustration')

    def test_cite_wrong_shape(self):
        self.refused(broken(lambda f: f['steps'][1].update(cite='pi0')), 'cite is null or')

    def test_cite_unknown_source(self):
        self.refused(broken(lambda f: f['steps'][1]['cite'].update(source='q')),
                     'which `sources` does not have')

    def test_cite_without_section(self):
        self.refused(broken(lambda f: f['steps'][1]['cite'].update(section='')), 'section')

    def test_a_fact_about_the_source_must_be_cited(self):
        self.refused(broken(lambda f: f['steps'][1].update(cite=None)), 'must cite one')

    def test_a_source_nobody_cites(self):
        def add(f):
            f['sources']['q'] = {'title': 'B', 'url': 'https://example.org/q'}
        self.refused(broken(add), 'never cited')


class Refinement(unittest.TestCase):
    PLAN = [0.5, -1.0, 2.0]
    NOISE = [0.3, 0.9, -0.4]

    def test_ten_steps_of_a_tenth(self):
        taus = bf.refine_taus()
        self.assertEqual(len(taus), 11)
        self.assertEqual(taus[0], 0)
        self.assertEqual(taus[-1], 1)
        for a, b in zip(taus, taus[1:]):
            self.assertAlmostEqual(b - a, 0.1)

    def test_tau_zero_is_the_noise(self):
        self.assertEqual(bf.path_at(self.PLAN, self.NOISE, 0), self.NOISE)

    def test_tau_one_is_the_plan(self):
        self.assertEqual(bf.path_at(self.PLAN, self.NOISE, 1), self.PLAN)

    def test_halfway_is_the_mean(self):
        mid = bf.path_at(self.PLAN, self.NOISE, 0.5)
        for m, a, e in zip(mid, self.PLAN, self.NOISE):
            self.assertAlmostEqual(m, (a + e) / 2)

    def test_the_chunk_is_fifty_actions(self):
        self.assertEqual(bf.CHUNK, 50)


class Page(unittest.TestCase):
    def setUp(self):
        self.flow = bf.load(ROOT)

    def body(self):
        return bf.render_body(self.flow, '<div id="lab"></div>', 50, esc)

    def test_every_step_is_listed_with_its_tag_and_picture(self):
        html = self.body()
        self.assertEqual(html.count('class="flow-item"'), 13)
        for step in self.flow['steps']:
            self.assertIn(esc(step['say']), html)
            self.assertIn(esc(bf.PICTURES[step['picture']][1]), html)
        for tag in bf.TAGS:
            self.assertIn(f'tag-{tag}', html)

    def test_a_cited_step_links_its_source_and_section(self):
        html = self.body()
        self.assertIn('href="https://arxiv.org/abs/2410.24164"', html)
        self.assertIn('section IV', html)

    def test_the_refinement_says_no_model_runs(self):
        text = bf.PICTURES['refine'][1]
        self.assertIn('No model runs', text)
        self.assertIn('perfectly trained', text)

    def test_the_panel_is_hidden_until_the_script_runs(self):
        self.assertIn('id="flow-panel" hidden', self.body())

    def test_the_controller_runs_at_the_rate_the_sentence_says(self):
        # Step 10's sentence says fifty times a second; the config is its source.
        self.assertEqual(bf.controller_rate(ROOT), 50)
        self.assertIn('fifty times a second', self.flow['steps'][9]['say'])

    def test_every_picture_has_a_tag_it_may_carry(self):
        for name, (tags, line) in bf.PICTURES.items():
            self.assertTrue(tags and set(tags) <= set(bf.TAGS), name)
            self.assertTrue(line.strip(), name)


if __name__ == '__main__':
    unittest.main()
