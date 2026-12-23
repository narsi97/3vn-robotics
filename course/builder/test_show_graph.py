"""Tests for the graph kind: each validate rule refused once, the topic scanner
on a fixture and on the real src/threevn_control, the frame tree on a small
URDF, the behaviour without vendor/, and the escaping.

Run from the repository root: python3 course/builder/test_show_graph.py
Needs PyYAML (build_lab, which parses the URDF, imports it). The real-URDF test
is skipped when vendor/ has not been fetched.
"""
import html
import re
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(ROOT / 'lab')]
import show_graph as G  # noqa: E402

PY = '''
from rclpy.action import ActionClient, ActionServer
class Alpha(Node):
    def __init__(self):
        self.p = self.create_publisher(Twist, '/cmd', 10)
        self.create_subscription(Odom, '/odom', self.cb, 10)
        self.create_subscription(Odom, '/odom', self.cb, 10)  # twice: one edge
        self.c = self.create_client(Trigger, '/reset')
        self.a = ActionClient(self, Fib, '/fib')
        self.q = self.create_publisher(Odom, f'/{self.ns}/dyn', 10)
class Beta(Node):
    def __init__(self):
        self.create_subscription(Twist, topic='/cmd', msg_type=Twist)
        self.create_service(Trigger, '/reset', self.srv)
        self.s = ActionServer(self, Fib, '/fib', self.run)
        self.create_publisher(Odom, '/odom', 10)
        self.create_publisher(Odom, '/cmd', 10)
def helper(node):
    node.create_publisher(Twist, '/free', 10)
'''

URDF = '''<robot name="t">
 <link name="base"/><link name="upper"/><link name="lower"/><link name="tip"/>
 <joint name="j1" type="revolute"><parent link="base"/><child link="upper"/></joint>
 <joint name="j2" type="prismatic"><parent link="upper"/><child link="lower"/></joint>
 <joint name="j3" type="fixed"><parent link="lower"/><child link="tip"/></joint>
</robot>'''

PROFILE = '''description:
  urdf: t/t.urdf
  fetch: make fetch-it
  anchor: {parent: world, child: base, xyz: [0, 0, 0]}
sensors:
  camera: {parent: base, xyz: [0, 0, 1]}
'''


def esc(t):
    return html.escape(str(t))


def make_root(pkgs=None, urdf=True, profile=PROFILE):
    d = Path(tempfile.mkdtemp())
    for pkg, files in (pkgs or {}).items():
        (d / 'src' / pkg).mkdir(parents=True)
        for name, text in files.items():
            (d / 'src' / pkg / name).write_text(text)
    cfg = d / 'src/threevn_robot_description/config'
    cfg.mkdir(parents=True)
    (cfg / 'so101_follower.yaml').write_text(profile)
    if urdf:
        (d / 'vendor/t').mkdir(parents=True)
        (d / 'vendor/t/t.urdf').write_text(URDF)
    return d


LESSON = {'id': 'x'}


def errs(spec, root):
    return G.validate(dict({'kind': 'graph'}, **spec), LESSON, root)


class Scanner(unittest.TestCase):
    def test_fixture(self):
        root = make_root({'pk': {'m.py': PY}})
        g = G.scan_packages(root, ['pk'])
        e = {(g['nodes'].get(a, a), g['nodes'].get(b, b), r)
             for a, b, r in g['edges']}
        self.assertIn(('Alpha', 'topic:/cmd', 'publishes'), e)
        self.assertIn(('topic:/odom', 'Alpha', 'subscribes'), e)
        self.assertIn(('Alpha', 'service:/reset', 'calls'), e)
        self.assertIn(('service:/reset', 'Beta', 'serves'), e)
        self.assertIn(('Alpha', 'action:/fib', 'acts'), e)
        self.assertIn(('action:/fib', 'Beta', 'serves'), e)
        self.assertIn(('topic:/cmd', 'Beta', 'subscribes'), e)   # keyword form
        self.assertIn(('m', 'topic:/free', 'publishes'), e)      # no class: file
        self.assertEqual(sum(1 for x in e if x[1] == 'Alpha'
                             and x[0] == 'topic:/odom'), 1)       # deduped
        self.assertEqual(g['unresolved'], 1)                      # the f-string
        self.assertFalse(any('dyn' in str(x) for x in e))
        self.assertEqual(g['things']['topic:/odom']['types'], ['Odom'])

    def test_skips_tests_dir(self):
        root = make_root({'pk': {'m.py': PY}})
        (root / 'src/pk/test').mkdir()
        (root / 'src/pk/test/t.py').write_text(
            "class T:\n  def f(s): s.create_publisher(X, '/only_in_test', 1)\n")
        self.assertNotIn('topic:/only_in_test',
                         G.scan_packages(root, ['pk'])['things'])

    def test_real_control(self):
        g = G.scan_packages(ROOT, ['threevn_control'])
        e = {(g['nodes'].get(a, a), g['nodes'].get(b, b), r)
             for a, b, r in g['edges']}
        # leader.py: self.trajectory = self.create_publisher(JointTrajectory,
        # '/arm_controller/joint_trajectory', 10) inside class Leader
        self.assertIn(('Leader', 'topic:/arm_controller/joint_trajectory',
                       'publishes'), e)
        # teleop.py: Teleop publishes cmd_vel
        self.assertIn(('Teleop', 'topic:/base_controller/cmd_vel',
                       'publishes'), e)
        # robot_client.py: RobotClient subscribes /joint_states and is a
        # client of the follow_joint_trajectory action
        self.assertIn(('topic:/joint_states', 'RobotClient', 'subscribes'), e)
        self.assertIn(('RobotClient',
                       'action:/arm_controller/follow_joint_trajectory',
                       'acts'), e)
        # robot_client.py builds a service name with an f-string
        self.assertGreaterEqual(g['unresolved'], 1)


class Validate(unittest.TestCase):
    def setUp(self):
        self.root = make_root({'pk': {'m.py': PY}})

    def refused(self, spec, text, root=None):
        out = errs(spec, root or self.root)
        self.assertTrue(any(text in m for m in out), (text, out))

    def test_ok(self):
        self.assertEqual(errs({'source': 'tf', 'focus': 'tip'}, self.root), [])
        self.assertEqual(errs({'source': 'topics', 'packages': ['pk'],
                               'focus': 'Beta'}, self.root), [])

    def test_unknown_key(self):
        self.refused({'source': 'tf', 'colour': 'red'}, 'unknown keys')

    def test_source_missing_or_wrong(self):
        self.refused({}, '`source` is required')
        self.refused({'source': 'dot'}, '`source` is required')

    def test_tf_with_packages(self):
        self.refused({'source': 'tf', 'packages': ['pk']}, '`packages` belongs')

    def test_tf_focus_unknown(self):
        self.refused({'source': 'tf', 'focus': 'nope'}, 'not in the robot')

    def test_topics_packages_missing(self):
        self.refused({'source': 'topics'}, '`packages` is required')
        self.refused({'source': 'topics', 'packages': []}, '`packages` is required')

    def test_package_not_dir(self):
        self.refused({'source': 'topics', 'packages': ['ghost']}, 'not a directory')

    def test_package_path(self):
        self.refused({'source': 'topics', 'packages': ['pk/sub']}, 'directly under')

    def test_package_twice(self):
        self.refused({'source': 'topics', 'packages': ['pk', 'pk']}, 'twice')

    def test_nothing_found(self):
        (self.root / 'src/empty').mkdir()
        (self.root / 'src/empty/a.py').write_text('x = 1\n')
        self.refused({'source': 'topics', 'packages': ['empty']}, 'nothing to draw')

    def test_syntax_error(self):
        (self.root / 'src/pk/bad.py').write_text('def (:\n')
        self.refused({'source': 'topics', 'packages': ['pk']}, 'cannot be read')

    def test_topics_focus_unknown(self):
        self.refused({'source': 'topics', 'packages': ['pk'], 'focus': 'Gamma'},
                     'not a node found')

    def test_focus_type_and_note_type(self):
        self.refused({'source': 'topics', 'packages': ['pk'], 'focus': 3},
                     'must be a frame or node name')
        self.refused({'source': 'tf', 'note': 4}, '`note` must be')


class Tf(unittest.TestCase):
    def test_tree(self):
        root = make_root()
        tf, why = G.load_tf(root)
        self.assertIsNone(why)
        self.assertEqual(tf['roots'], ['world'])
        self.assertEqual(
            [(j['parent'], j['child'], j['type']) for j in tf['joints']],
            [('world', 'base', 'fixed'), ('base', 'upper', 'revolute'),
             ('upper', 'lower', 'prismatic'), ('lower', 'tip', 'fixed'),
             ('base', 'camera_link', 'fixed'),
             ('camera_link', 'camera_optical_frame', 'fixed')])
        v, e, facts = G.tf_model(tf)
        self.assertIn('Parent: base, through the revolute joint j1.',
                      facts['upper'])
        self.assertTrue(facts['tip'][1].startswith('Children: none'))

    def test_render(self):
        root = make_root()
        out = G.render({'kind': 'graph', 'source': 'tf', 'focus': 'upper'},
                       LESSON, root, esc, esc)
        self.assertIn('<svg', out)
        self.assertIn('aria-hidden="true"', out)
        self.assertIn('j2 (prismatic)', out)
        self.assertEqual(out.count('is-focus'), 2)  # the box and the list item
        self.assertIn('class="gr-panel" role="status" aria-live="polite"', out)
        self.assertIn('data-show="graph"', out)
        self.assertNotIn('<figcaption', out)
        self.assertNotIn('<script', out)

    def test_caption_tf(self):
        self.assertIn('not a live /tf', G.caption({'source': 'tf'}, LESSON,
                                                  make_root()))

    def test_real_urdf(self):
        tf, why = G.load_tf(ROOT)
        if tf is None:
            self.skipTest(why)
        self.assertIn('world', tf['roots'])
        self.assertIn('gripper_frame_link', tf['links'])
        self.assertIn('camera_optical_frame', tf['links'])
        self.assertEqual(len(tf['roots']), 1)


class NoVendor(unittest.TestCase):
    def setUp(self):
        self.root = make_root(urdf=False)

    def test_validate_passes(self):
        self.assertEqual(errs({'source': 'tf'}, self.root), [])
        # a focus cannot be checked against a description that is not there
        self.assertEqual(errs({'source': 'tf', 'focus': 'anything'}, self.root), [])

    def test_render_says_so(self):
        out = G.render({'kind': 'graph', 'source': 'tf'}, LESSON, self.root,
                       esc, esc)
        self.assertIn('was not fetched', out)
        self.assertIn('make fetch-it', out)
        self.assertNotIn('<svg', out)

    def test_caption_says_so(self):
        self.assertIn('fetched', G.caption({'source': 'tf'}, LESSON, self.root))

    def test_no_profile(self):
        d = Path(tempfile.mkdtemp())
        tf, why = G.load_tf(d)
        self.assertIsNone(tf)
        self.assertIn('profile', why)


class Escaping(unittest.TestCase):
    def test_names_are_escaped(self):
        evil = '<img src=x onerror=alert(1)>'
        src = (f"class A:\n def f(s):\n  s.create_publisher(T, '/a\"{evil}', 1)\n"
               f"class {'B'}:\n pass\n")
        root = make_root({'pk': {'m.py': src}})
        out = G.render({'kind': 'graph', 'source': 'topics',
                        'packages': ['pk']}, LESSON, root, esc, esc)
        self.assertNotIn('<img', out)
        self.assertIn('&lt;img', out)
        # every attribute value is closed: no raw quote inside data-id
        for m in re.finditer(r'data-id="([^"]*)"', out):
            self.assertNotIn('<', m.group(1))

    def test_tf_names_escaped(self):
        root = make_root()
        (root / 'vendor/t/t.urdf').write_text(
            URDF.replace('name="tip"', 'name="&lt;b&gt;tip"'))
        out = G.render({'kind': 'graph', 'source': 'tf'}, LESSON, root, esc, esc)
        self.assertNotIn('<b>', out)

    def test_render_topics_and_caption(self):
        root = make_root({'pk': {'m.py': PY}})
        spec = {'kind': 'graph', 'source': 'topics', 'packages': ['pk'],
                'focus': 'Beta'}
        out = G.render(spec, LESSON, root, esc, esc)
        self.assertIn('Publishes /cmd (Twist).', out)
        self.assertIn('written with different types: Twist, Odom', out)
        self.assertIn('Served by Beta.', out)
        self.assertEqual(out.count('class="gr-v gr-node is-focus"'), 1)
        cap = G.caption(spec, LESSON, root)
        self.assertIn('topics built at run time are not shown', cap)
        self.assertIn('1 call with a computed name was left out', cap)


class Layout(unittest.TestCase):
    def test_cycle_and_wrap(self):
        ids = [f'n{i}' for i in range(9)] + ['t']
        edges = [(f'n{i}', 't') for i in range(9)] + [('t', 'n0')]
        pos, (w, h) = G.layout(ids, edges)
        self.assertEqual(set(pos), set(ids))
        self.assertLessEqual(w, G.MAX_ROW * (G.BOX_W + G.GAP_X) + 2 * G.PAD)


if __name__ == '__main__':
    unittest.main()
