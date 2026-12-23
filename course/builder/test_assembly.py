#!/usr/bin/env python3
"""
The assembly checker must refuse a bad file. `make course-check` runs
this after checking the real one.

Each case takes the course's own guide, breaks one thing a person could
plausibly get wrong, and expects the checker to say so. The cases cover
the mistakes that could cost a learner parts or hours; the checker's
shape rules (a missing title, an unknown group) have none.
"""

import copy
import datetime
import math
import pathlib
import sys
import unittest

import yaml

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(1, str(ROOT / 'lab'))
import build_assembly as ba  # noqa: E402
import build_lab  # noqa: E402
PROFILE = 'so101_follower'
REAL = ba.load(ROOT, PROFILE)
ROBOT = yaml.safe_load((ROOT / 'src/threevn_robot_description/config' /
                        f'{PROFILE}.yaml').read_text())


def item(data, section, ident):
    return next(x for x in data[section] if x['id'] == ident)


def own_ports(data, ident):
    """A part's ports, unshared: the YAML's anchors give servos one list."""
    part = item(data, 'parts', ident)
    part['ports'] = copy.deepcopy(part['ports'])
    return part['ports']


def settle_power(data, volts, board=(4.5, 6.0), servo=(4.5, 8.4)):
    """The power question answered: numbers in, holds off."""
    own_ports(data, 'supply')[0]['volts'] = volts
    own_ports(data, 'board')[0]['accepts'] = list(board)
    for n in range(1, 7):
        for port in own_ports(data, f'motor-{n}'):
            port['accepts'] = list(servo)
    data['questions'] = {}
    for step in data['steps']:
        if step.pop('hold', None):
            step['do'] = ['Do the thing.']
            step['check'] = 'It happened.'


class RealFile(unittest.TestCase):

    def test_the_courses_guide_passes(self):
        self.assertEqual(ba.validate(REAL, ROBOT), [])

    def test_every_power_step_is_on_hold_and_says_nothing_to_do(self):
        held = [s for s in REAL['steps'] if s.get('hold')]
        self.assertEqual({s['id'] for s in held}, {'motor-ids', 'usb-and-power', 'calibrate'})
        for step in held:
            self.assertFalse(set(step) & set(ba.FOLLOWABLE), step['id'])

    def test_a_settled_voltage_that_everything_takes_passes(self):
        data = copy.deepcopy(REAL)
        settle_power(data, 5)
        self.assertEqual(ba.validate(data, ROBOT), [])

    def test_pages_render_with_no_instructions_on_held_steps(self):
        rendered = {name: body for name, _, body in ba.pages(REAL, ba.esc)}
        self.assertEqual(len(rendered), len(REAL['steps']) + 1)
        for sid in ('motor-ids', 'usb-and-power', 'calibrate'):
            body = rendered[f'build-{sid}.html']
            self.assertIn('On hold', body)
            self.assertNotIn('<h2>Do it</h2>', body)
            self.assertNotIn('lerobot-', body)

    def test_the_diagram_has_one_wire_per_connection(self):
        self.assertEqual(ba.wiring_svg(REAL).count('<g class="wire'), len(REAL['connections']))


class Broken(unittest.TestCase):

    def refused(self, break_it, expect, data=None):
        data = copy.deepcopy(data or REAL)
        break_it(data)
        errors = ba.validate(data, ROBOT)
        self.assertTrue(any(expect in e for e in errors),
                        f'no error containing {expect!r} in {errors}')

    def test_a_name_split_by_an_unquoted_comma(self):
        split = yaml.safe_load('{id: ph0, kind: tool, name: Phillips screwdriver, size 0}')
        self.refused(lambda d: d['parts'].append(dict(split, id='ph9')), "unknown key 'size 0'")

    def test_a_misspelt_key_on_a_step(self):
        self.refused(lambda d: item(d, 'steps', 'joint-1').update(warning=['Careful.']),
                     "unknown key 'warning'")

    def test_parts_that_do_not_add_up(self):
        self.refused(lambda d: item(d, 'parts', 'm3x6').update(qty=49), 'the steps use 50')

    def test_a_step_using_a_part_that_does_not_exist(self):
        self.refused(lambda d: item(d, 'steps', 'joint-1')['uses'].update({'m4x10': 2}),
                     'which is not a part')

    def test_a_tool_that_is_not_in_the_list(self):
        self.refused(lambda d: item(d, 'steps', 'joint-1')['tools'].append('drill'),
                     'is not a tool')

    def test_a_port_filled_twice(self):
        self.refused(lambda d: item(d, 'connections', 'chain-3').update(to='motor-2.in'),
                     'already holds')

    def test_a_wire_to_a_port_that_does_not_exist(self):
        self.refused(lambda d: item(d, 'connections', 'chain-3').update(to='motor-3.extra'),
                     'is not a port')

    def test_a_connection_no_step_makes(self):
        self.refused(lambda d: item(d, 'steps', 'wire-chain')['connects'].remove('chain-4'),
                     'no step makes it')

    def test_a_cable_count_that_disagrees_with_the_wiring(self):
        self.refused(lambda d: item(d, 'parts', 'servo-cable').update(qty=7), 'connections use it')

    def test_a_gap_in_the_servo_chain(self):
        self.refused(lambda d: d['connections'].remove(item(d, 'connections', 'chain-4')),
                     'does not reach motor-4')

    def test_a_branch_in_the_servo_chain(self):
        def branch(d):
            own_ports(d, 'motor-2').append({'id': 'third', 'kind': 'bus'})
            item(d, 'connections', 'chain-4').update({'from': 'motor-2.third'})
        self.refused(branch, 'branches')

    def test_two_servos_with_one_id(self):
        self.refused(lambda d: item(d, 'parts', 'motor-3').update(bus_id=2), 'bus id 2')

    def test_an_id_the_robot_profile_disagrees_with(self):
        self.refused(lambda d: item(d, 'parts', 'motor-1').update(bus_id=7), 'the profile gives')

    def test_fitting_a_servo_before_its_id_is_set(self):
        def reorder(d):
            ids = d['steps'].pop(d['steps'].index(item(d, 'steps', 'motor-ids')))
            d['steps'].append(ids)
        self.refused(reorder, 'before any step sets its id')

    def test_a_held_step_with_instructions(self):
        self.refused(lambda d: item(d, 'steps', 'calibrate').update(do=['Plug it in.']),
                     'may not carry do')

    def test_a_power_step_taken_off_hold(self):
        def release(d):
            step = item(d, 'steps', 'motor-ids')
            del step['hold']
            step.update(do=['x'], check='y')
        self.refused(release, 'must `hold`')

    def test_forgetting_needs_power_does_not_unhold_a_power_connection(self):
        def release(d):
            step = item(d, 'steps', 'usb-and-power')
            del step['hold'], step['needs_power']
            step.update(do=['x'], check='y')
        self.refused(release, 'must `hold`')

    def test_a_supply_the_board_cannot_take(self):
        data = copy.deepcopy(REAL)
        settle_power(data, 5, board=(9, 12.6))
        self.refused(lambda d: None, 'gives 5 V but board.power takes 9 to 12.6 V', data)

    def test_a_supply_a_servo_down_the_chain_cannot_take(self):
        data = copy.deepcopy(REAL)
        settle_power(data, 12, board=(9, 12.6), servo=(4.5, 8.4))
        self.refused(lambda d: None, 'servo motor-6: takes 4.5 to 8.4 V', data)

    def test_a_question_nobody_wrote_down(self):
        self.refused(lambda d: d.update(questions={}), 'is not in `questions`')

    def test_built_without_saying_who_and_when(self):
        self.refused(lambda d: item(d, 'steps', 'joint-1').update(verified='built'),
                     'needs `built:`')

    def test_built_with_a_note_and_a_date_passes(self):
        data = copy.deepcopy(REAL)
        item(data, 'steps', 'joint-1').update(
            verified='built', built={'date': datetime.date(2027, 1, 5), 'note': 'Built it.'})
        self.assertEqual(ba.validate(data, ROBOT), [])


class DebuggerStops(unittest.TestCase):
    """
    The lab's debugger halts on lines found by their text (course/traces.yaml).
    Here because this is the course check's test file; the rule is build_lab's.
    """

    SNIPPET = {'symbol': 'f', 'start': 10, 'code': 'def f():\n    a = 1\n    b = a\n    return b'}

    def problems(self, stops):
        return build_lab.check_stops('span', stops, self.SNIPPET)

    def test_a_stop_on_one_line_passes_and_has_its_line_number(self):
        self.assertEqual(self.problems([{'at': 'b = a'}]), [])
        self.assertEqual(build_lab.stop_lines(self.SNIPPET, 'b = a'), [12])

    def test_a_stop_whose_line_is_gone(self):
        self.assertIn('is on 0 lines', self.problems([{'at': 'c = 2'}])[0])

    def test_a_stop_that_could_be_two_lines(self):
        self.assertIn('is on 2 lines', self.problems([{'at': ' = '}])[0])

    def test_a_span_with_no_stops(self):
        self.assertIn('no `stops`', self.problems(None)[0])

    def test_a_misspelt_key(self):
        self.assertIn('unknown var', self.problems([{'at': 'b = a', 'var': {}}])[0])


class FittedParts(unittest.TestCase):
    """
    A part fitted to the real arm (the profile's `fitted:` block, the table
    clamp): its form, where it stops a joint, and which lessons have it.
    Here because this is the course check's test file; the rules are
    build_lab's.
    """

    def part(self, **change):
        part = copy.deepcopy(ROBOT['fitted']['clamp'])
        part.update(change)
        return {'fitted': {'clamp': part}}

    def test_the_profile_s_clamp_passes(self):
        self.assertEqual(build_lab.validate_fitted(ROBOT), [])

    def test_where_it_sits_must_say_how_that_is_known(self):
        errors = build_lab.validate_fitted(self.part(placement='eyeballed'))
        self.assertTrue(any('`placement` is one of' in e for e in errors), errors)

    def test_a_measured_stop_needs_a_tolerance(self):
        measured = copy.deepcopy(ROBOT['fitted']['clamp']['measured'])
        del measured['within_deg']
        errors = build_lab.validate_fitted(self.part(measured=measured))
        self.assertTrue(any('within_deg' in e for e in errors), errors)

    def test_measured_that_is_not_a_mapping_is_a_problem_not_a_crash(self):
        for value in ('2026-12-10', [1, 2], 5):
            errors = build_lab.validate_fitted(self.part(measured=value))
            self.assertTrue(any('`measured` is a mapping' in e for e in errors), errors)

    def test_a_shape_upside_down(self):
        shapes = copy.deepcopy(ROBOT['fitted']['clamp']['shapes'])
        shapes[0]['z_mm'] = [10, -10]
        errors = build_lab.validate_fitted(self.part(shapes=shapes))
        self.assertTrue(any('bottom lower' in e for e in errors), errors)

    def test_a_part_the_lab_does_not_draw(self):
        errors = build_lab.validate_fitted({'fitted': {'vice': ROBOT['fitted']['clamp']}})
        self.assertTrue(any('draws only' in e for e in errors), errors)

    # A unit square at x, y 0.5..1.5, 1 high, and one point at radius 1 on
    # the x axis, turning about the origin. Anticlockwise, its circle meets
    # the square's lower edge at 30 deg; clockwise, its left edge at 300.
    SQUARE = [([(0.5, 0.5), (1.5, 0.5), (1.5, 1.5), (0.5, 1.5)], 0.0, 1.0)]

    def test_the_first_contact_each_way(self):
        up, down = build_lab._first_contact([(1.0, 0.0, 0.5)], (0.0, 0.0), 1, self.SQUARE)
        self.assertAlmostEqual(up, math.pi / 6)
        self.assertAlmostEqual(down, 2 * math.pi - math.pi / 3)

    def test_a_clockwise_joint_meets_it_the_other_way_round(self):
        up, down = build_lab._first_contact([(1.0, 0.0, 0.5)], (0.0, 0.0), -1, self.SQUARE)
        self.assertAlmostEqual(up, 2 * math.pi - math.pi / 3)
        self.assertAlmostEqual(down, math.pi / 6)

    def test_a_point_above_the_part_never_meets_it(self):
        self.assertEqual(build_lab._first_contact([(1.0, 0.0, 2.0)], (0.0, 0.0), 1, self.SQUARE),
                         (None, None))

    def test_a_point_already_inside_is_a_stop_at_zero(self):
        self.assertEqual(build_lab._first_contact([(1.0, 1.0, 0.5)], (0.0, 0.0), 1, self.SQUARE),
                         (0.0, 0.0))

    def test_a_fitted_part_stays_from_its_lesson_on(self):
        view = [{'id': 's', 'scene': {'adds': ['bus']},
                 'lessons': [{'id': 'before'}, {'id': 'fits', 'lab': {'fits': ['clamp']}},
                             {'id': 'after'}]}]
        have = build_lab.scenes(view)
        self.assertNotIn('clamp', have['before'][0])
        self.assertIn('clamp', have['fits'][0])
        self.assertIn('clamp', have['after'][0])
        self.assertIn('clamp', build_lab.stage_scenes(view)['s'][0])

    def test_a_lesson_cannot_fit_what_the_profile_lacks(self):
        lab = {'brief': 'b', 'fits': ['clamp'],
               'tasks': [{'do': 'd', 'check': {'joint': 'shoulder_pan', 'at': 'upper'}}]}
        facts = {'joints': ['shoulder_pan'], 'poses': [], 'limits': {}, 'steps': None, 'fitted': []}
        errors = build_lab.validate_lab('lesson x', lab, facts, ['sliders'])
        self.assertTrue(any('no `fitted: clamp:` block' in e for e in errors), errors)
        facts['fitted'] = ['clamp']
        self.assertEqual(build_lab.validate_lab('lesson x', lab, facts, ['sliders']), [])
        lab['fits'] = ['vice']
        self.assertTrue(any('not a part the lab draws' in e
                            for e in build_lab.validate_lab('lesson x', lab, facts, ['sliders'])))

    @unittest.skipUnless((ROOT / build_lab.VENDOR / ROBOT['description']['urdf']).is_file(),
                         'needs the fetched description (make so101-fetch)')
    def test_the_lab_stops_the_base_where_the_real_arm_stopped(self):
        self.assertEqual(build_lab.check_fitted(ROOT, ROBOT), [])
        # Turned 10 degrees more, it no longer agrees, and says so.
        moved = copy.deepcopy(ROBOT)
        moved['fitted']['clamp']['yaw_deg'] += 10
        errors = build_lab.check_fitted(ROOT, moved)
        self.assertTrue(errors and 'shoulder_pan' in errors[0] and 'Move the part' in errors[0], errors)


class ArmRanges(unittest.TestCase):
    """
    Where THIS arm turns a joint, in place of the description's limit (the
    profile's `range_rad`): the follower's wrist roll, its gripper a quarter
    turn round on the roll's horn, turns -97..+250 deg, not -157..+163.
    """

    def test_the_profile_s_ranges_are_inside_their_servos(self):
        self.assertEqual(build_lab.validate_ranges(ROBOT), [])

    def test_a_range_kept_after_its_zero_moved_runs_past_the_servo(self):
        moved = copy.deepcopy(ROBOT)
        moved['joints']['wrist_roll']['zero_count'] = 2089      # the zero before 2026-12-16
        errors = build_lab.validate_ranges(moved)
        self.assertTrue(errors and 'wrist_roll' in errors[0] and 'past its servo' in errors[0], errors)

    def test_a_range_is_lower_then_upper(self):
        backwards = copy.deepcopy(ROBOT)
        backwards['joints']['wrist_roll']['range_rad'] = [4.3, -1.6]
        self.assertTrue(any('lower first' in e for e in build_lab.validate_ranges(backwards)))

    @unittest.skipUnless((ROOT / build_lab.VENDOR / ROBOT['description']['urdf']).is_file(),
                         'needs the fetched description (make so101-fetch)')
    def test_the_lab_turns_the_roll_over_the_arm_s_range(self):
        joints = {j['name']: j for j in build_lab.robot_model(ROOT, ROBOT)['joints']}
        self.assertEqual([joints['wrist_roll']['lower'], joints['wrist_roll']['upper']],
                         ROBOT['joints']['wrist_roll']['range_rad'])
        self.assertLess(joints['shoulder_pan']['upper'], 2.0, 'the others keep the description\'s')


class AnotherShape(unittest.TestCase):
    """
    The schema is not about a daisy chain: a controller with a signal wire
    per servo, no bus ids and nothing unsettled must pass and draw.
    """

    DATA = yaml.safe_load("""
robot: two_pwm
title: Two PWM servos
summary: A shape the SO-101 does not have.
sources: {own: 'https://example.test/'}
controller: mcu
parts:
  - {id: mcu, kind: electronic, name: Microcontroller, qty: 1,
     ports: [{id: power, kind: power, accepts: [4.8, 5.5]},
             {id: d1, kind: signal}, {id: d2, kind: signal}, {id: d3, kind: signal}]}
  - {id: psu, kind: electronic, name: Supply, qty: 1,
     ports: [{id: out, kind: power, volts: 5}]}
  - {id: s1, kind: servo, name: Servo one, qty: 1, ports: [{id: sig, kind: signal}]}
  - {id: s2, kind: servo, name: Servo two, qty: 1, ports: [{id: sig, kind: signal}]}
  - {id: s3, kind: servo, name: Servo three, qty: 1, ports: [{id: sig, kind: signal}]}
  - {id: wire, kind: cable, name: Wire, qty: 4}
connections:
  - {id: p, from: psu.out, to: mcu.power, cable: wire}
  - {id: a, from: mcu.d1, to: s1.sig, cable: wire}
  - {id: b, from: mcu.d2, to: s2.sig, cable: wire}
  - {id: c, from: mcu.d3, to: s3.sig, cable: wire}
steps:
  - {id: all, group: wire, title: Wire it, summary: All of it., source: own,
     verified: documented, fits: [s1, s2, s3], connects: [p, a, b, c], needs_power: true,
     uses: {mcu: 1, psu: 1, s1: 1, s2: 1, s3: 1, wire: 4}, do: [Wire it.], check: It is wired.}
""")

    def test_passes(self):
        self.assertEqual(ba.validate(self.DATA), [])

    def test_draws_every_wire(self):
        self.assertEqual(ba.wiring_svg(self.DATA).count('<g class="wire'), 4)

    def test_a_servo_with_no_wire_is_refused(self):
        data = copy.deepcopy(self.DATA)
        data['connections'].pop()
        data['steps'][0]['connects'].pop()
        self.assertTrue(any('needs one signal wire' in e for e in ba.validate(data)))


if __name__ == '__main__':
    unittest.main()
