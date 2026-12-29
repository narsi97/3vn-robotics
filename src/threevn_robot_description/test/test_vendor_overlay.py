# Copyright 2026 3VN Systems
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
The overlay that turns somebody else's URDF into a robot this stack runs.

Tested against a small stand-in (fixtures/toy_arm.urdf), not against the
SO-101 itself: that description is fetched, not committed, and a test
that needs the network to run is a test that will be skipped in exactly
the place it matters. The stand-in has the properties the overlay
exists for -- no world link, a relative mesh path, placeholder limits --
with numbers small enough to check by hand.

test_so101_profile.py then checks the real profile against the real
description, when it has been fetched.
"""
import hashlib
import math
import pathlib
import xml.etree.ElementTree as ET

import pytest
from threevn_robot_description import describe as describing
from urdf_parser_py.urdf import URDF
import yaml

FIXTURES = pathlib.Path(__file__).parent / 'fixtures'
TOY = FIXTURES / 'toy_arm.yaml'
TOY_URDF = FIXTURES / 'toy_arm.urdf'


@pytest.fixture(autouse=True)
def vendor_is_the_fixtures_directory(monkeypatch):
    """Point the vendor root at the fixtures, for every test here."""
    monkeypatch.setenv('THREEVN_VENDOR_DIR', str(FIXTURES))


def _root(target='mock', controllers=''):
    return ET.fromstring(
        describing.describe(TOY, target=target, controllers=controllers))


# -- what the overlay adds ---------------------------------------------

def test_the_arm_is_anchored_to_the_world():
    """
    The description's root is `world`, joined rigidly to the arm's base.

    Upstream has no world link, so its base is a free body: spawned as
    shipped, the arm falls over the first time a joint moves.
    """
    robot = URDF.from_xml_string(describing.describe(TOY))
    assert robot.get_root() == 'world'
    anchor = robot.joint_map['world_to_base_link']
    assert anchor.type == 'fixed'
    assert (anchor.parent, anchor.child) == ('world', 'base_link')


def test_the_robot_is_named_after_its_profile():
    """Spawned and reported under OUR name for it, not upstream's file name."""
    assert _root().get('name') == 'toy_arm'


def test_mesh_paths_are_absolute_and_exist():
    """
    Every mesh is a file:// URL to a file that is really there.

    `assets/x.stl` works for a tool handed the FILE and fails for one
    handed the STRING -- which is how the simulator's spawner and
    robot_state_publisher both get the description.
    """
    meshes = [m.get('filename') for m in _root().iter('mesh')]
    assert meshes, 'the fixture is supposed to have a mesh'
    for name in meshes:
        assert name.startswith('file:///'), name
        assert pathlib.Path(name[len('file://'):]).is_file(), name


def test_limits_are_derived_from_the_servo_not_taken_from_upstream():
    """
    Effort and velocity come from the datasheet through the derating.

    stall 2.0 N.m x 0.5 = 1.0, no-load 4.0 rad/s x 0.25 = 1.0. Upstream
    says 10 and 10 for every joint, which nobody measured.
    """
    for joint in _root().iter('joint'):
        limit = joint.find('limit')
        if limit is None:
            continue
        assert float(limit.get('effort')) == pytest.approx(1.0)
        assert float(limit.get('velocity')) == pytest.approx(1.0)


def test_position_limits_are_upstreams_untouched():
    """The overlay changes what the motor can do, never where the joint stops."""
    limits = {j.get('name'): j.find('limit')
              for j in _root().iter('joint') if j.find('limit') is not None}
    assert (limits['j_b'].get('lower'), limits['j_b'].get('upper')) == \
        ('-0.5', '1.5')


def test_servo_joints_get_the_friction_a_gearbox_has():
    """
    Every servo-driven joint gains <dynamics>; nothing else does.

    Upstream's joints are frictionless hinges. In the simulator that is
    not a detail: a jaw with no friction, closed while gravity helped
    it along, sat at its velocity limit all the way into its hard stop
    -- and the physics engine does not drive a joint that is on a limit.

    The fixed joints are left alone, and so are the <joint> elements
    inside a <transmission>, which are references and not joints.
    """
    root = _root()
    dynamics = {j.get('name'): j.find('dynamics')
                for j in root.findall('joint')}
    for name in ('j_a', 'j_b', 'j_jaw'):
        assert dynamics[name] is not None, name
        assert float(dynamics[name].get('damping')) == pytest.approx(0.05)
        assert float(dynamics[name].get('friction')) == pytest.approx(0.01)
    assert dynamics['tip_joint'] is None
    assert dynamics['world_to_base_link'] is None
    for transmission in root.iter('transmission'):
        for reference in transmission.iter('joint'):
            assert reference.find('dynamics') is None


def test_the_upstream_file_is_never_modified():
    """Describing it, on every target, leaves vendor's copy byte-identical."""
    before = hashlib.sha256(TOY_URDF.read_bytes()).hexdigest()
    for target in ('mock', 'gz', 'feetech'):
        describing.describe(TOY, target=target)
    assert hashlib.sha256(TOY_URDF.read_bytes()).hexdigest() == before


# -- the hardware seam, for a robot we did not design ------------------

def _control(root):
    blocks = root.findall('ros2_control')
    assert len(blocks) == 1, 'exactly one ros2_control block'
    return blocks[0]


@pytest.mark.parametrize('target,plugin', [
    ('mock', 'mock_components/GenericSystem'),
    ('gz', 'gz_ros2_control/GazeboSimSystem'),
    ('feetech', 'toy_hardware/ToySystemInterface'),
])
def test_each_target_selects_exactly_its_plugin(target, plugin):
    """One plugin per description, chosen by the target and nothing else."""
    plugins = [p.text for p in _control(_root(target)).iter('plugin')]
    assert plugins == [plugin]


def test_only_the_simulator_target_mentions_the_simulator():
    """
    A description bound for real hardware contains no Gazebo at all.

    The same property test_ros2_control_targets.py asserts for our own
    arm: the seam is real only if nothing leaks through it.
    """
    for target in ('mock', 'feetech'):
        text = describing.describe(TOY, target=target)
        assert '<gazebo' not in text and 'gz_ros2_control' not in text, target
    assert '<gazebo' in describing.describe(TOY, target='gz')


def test_gz_target_is_told_where_the_controllers_are():
    """The simulator hosts controller_manager, so it gets the parameters file."""
    root = _root('gz', controllers='/somewhere/controllers.yaml')
    assert root.find('gazebo/plugin/parameters').text == \
        '/somewhere/controllers.yaml'


def test_every_commanded_joint_has_interfaces_mirroring_its_limits():
    """Arm joints then the gripper, each with position limits from the URDF."""
    joints = _control(_root()).findall('joint')
    assert [j.get('name') for j in joints] == ['j_a', 'j_b', 'j_jaw']
    j_b = joints[1]
    params = {p.get('name'): p.text
              for p in j_b.find('command_interface').findall('param')}
    assert params == {'min': '-0.5', 'max': '1.5'}
    assert [s.get('name') for s in j_b.findall('state_interface')] == \
        ['position', 'velocity']


def test_only_real_hardware_is_told_the_servo_ids():
    """
    Bus ids reach the hardware target and no other.

    A simulator has no bus. An id parameter there would be one more
    thing that differs between descriptions for no reason.
    """
    def ids(target):
        return {j.get('name'): p.text
                for j in _control(_root(target)).findall('joint')
                for p in j.findall('param') if p.get('name') == 'id'}

    assert ids('feetech') == {'j_a': '1', 'j_b': '2', 'j_jaw': '3'}
    assert ids('mock') == {} and ids('gz') == {}


def test_only_real_hardware_is_told_the_calibration():
    """
    Each servo's zero and direction reach the hardware target, as declared.

    They are how counts become radians on an assembled arm. The fixture
    gives one joint a reversed servo and an offset zero, and leaves one
    with none at all: a joint that declares no calibration gets no
    parameter, and the plugin's own default applies.
    """
    def calibration(target):
        return {j.get('name'): {p.get('name'): p.text for p in j.findall('param')
                                if p.get('name') in ('zero_count', 'direction')}
                for j in _control(_root(target)).findall('joint')}

    assert calibration('feetech') == {
        'j_a': {'zero_count': '2048', 'direction': '1'},
        'j_b': {'zero_count': '2100', 'direction': '-1'},
        'j_jaw': {},
    }
    assert calibration('mock') == {'j_a': {}, 'j_b': {}, 'j_jaw': {}}


def test_where_the_hardware_is_can_be_overridden_for_one_run():
    """
    Transport and endpoint can be replaced without editing the profile.

    One profile then reaches a serial device on a Linux host, the same
    bus through a TCP port on a Mac, and a simulated bus with nothing
    plugged in.
    """
    text = describing.describe(TOY, target='feetech', hardware={
        'transport': 'tcp', 'endpoint': '127.0.0.1:6560'})
    hardware = _control(ET.fromstring(text)).find('hardware')
    params = {p.get('name'): p.text for p in hardware.findall('param')}
    assert params['transport'] == 'tcp'
    assert params['endpoint'] == '127.0.0.1:6560'
    assert params['baud'] == '1000000', 'what was not overridden is kept'


def test_an_empty_override_means_use_the_profile():
    """A launch argument left at its default changes nothing."""
    assert describing.describe(TOY, target='feetech', hardware={
        'transport': '', 'endpoint': ''}) == \
        describing.describe(TOY, target='feetech')


def test_an_override_the_profile_does_not_declare_is_refused():
    """
    A misspelt parameter is an error here, not a default over there.

    Passed through, `endpiont` would be ignored by the plugin, and the
    robot would start on the very device the override was meant to
    avoid.
    """
    with pytest.raises(describing.DescriptionUnavailable) as excinfo:
        describing.describe(TOY, target='feetech',
                            hardware={'endpiont': '127.0.0.1:6560'})
    assert 'endpoint' in str(excinfo.value)
    with pytest.raises(describing.DescriptionUnavailable):
        describing.describe(TOY, target='feetech',
                            hardware={'plugin': 'other/Plugin'})


def test_hardware_overrides_on_a_target_with_no_hardware_are_refused():
    """`endpoint:=...` with target:=mock is a mistake, and says so."""
    with pytest.raises(describing.DescriptionUnavailable):
        describing.describe(TOY, target='mock',
                            hardware={'endpoint': '127.0.0.1:6560'})


def test_the_hardware_target_is_the_one_the_profile_declares():
    """A vendor arm's real target is read from its profile; ours is esp32."""
    assert describing.hardware_target(TOY) == 'feetech'
    assert describing.hardware_target('threevn_arm_v1') == 'esp32'


# -- preflight ----------------------------------------------------------

def test_preflight_names_a_serial_device_that_is_not_there():
    """
    A missing device is reported before anything is launched.

    Without this it surfaces as controller_manager aborting, which
    reads as a crash rather than as "nothing is plugged in".
    """
    problem = describing.preflight(TOY, exists=lambda path: False)
    assert 'No device at /dev/null inside the container' in problem
    assert 'BUS=fake' in problem, 'the message should offer the rehearsal'


def test_preflight_is_silent_when_the_device_exists():
    """Nothing to say is None."""
    assert describing.preflight(TOY, exists=lambda path: True) is None


def test_preflight_cannot_judge_a_tcp_endpoint_and_does_not_pretend_to():
    """A socket is checked by connecting, which is the plugin's job."""
    assert describing.preflight(
        TOY, {'transport': 'tcp', 'endpoint': '127.0.0.1:6560'},
        exists=lambda path: False) is None


def test_preflight_checks_the_overridden_path_not_the_profiles():
    """`ENDPOINT=/dev/ttyUSB0` is the path that has to exist."""
    seen = []

    def exists(path):
        seen.append(path)
        return False

    describing.preflight(TOY, {'endpoint': '/dev/ttyUSB7'}, exists=exists)
    assert seen == ['/dev/ttyUSB7']


def test_hardware_parameters_come_from_the_profile():
    """Endpoint, baud and rate are passed through; the plugin name is not."""
    hardware = _control(_root('feetech')).find('hardware')
    params = {p.get('name'): p.text for p in hardware.findall('param')}
    assert params == {'transport': 'serial', 'endpoint': '/dev/null',
                      'baud': '1000000', 'control_rate_hz': '50'}


def test_an_unknown_target_is_refused_with_the_ones_that_exist():
    """`target:=esp32` on a robot with no ESP32 says what it does have."""
    with pytest.raises(describing.DescriptionUnavailable) as excinfo:
        describing.describe(TOY, target='esp32')
    assert 'feetech' in str(excinfo.value) and 'mock' in str(excinfo.value)
    assert describing.targets(TOY) == ['mock', 'gz', 'feetech']


# -- collision geometry -------------------------------------------------

def test_a_box_collision_is_the_meshs_bounding_box_in_the_same_place():
    """
    `box` replaces a mesh collision with that mesh's bounds.

    The fixture mesh spans x 0..0.1, y -0.01..0.01, z 0..0.02, so the
    box is 0.1 x 0.02 x 0.02 centred at (0.05, 0, 0.01) in the mesh
    frame. The collision sits at z = 0.5 turned a quarter turn about z,
    which carries that centre to (0, 0.05, 0.01): the box belongs at
    (0, 0.05, 0.51).
    """
    link = next(lk for lk in _root().iter('link') if lk.get('name') == 'link_a')
    collision = link.find('collision')
    assert collision.find('geometry/mesh') is None
    size = [float(v) for v in collision.find('geometry/box').get('size').split()]
    assert size == pytest.approx([0.1, 0.02, 0.02])
    xyz = [float(v) for v in collision.find('origin').get('xyz').split()]
    assert xyz == pytest.approx([0.0, 0.05, 0.51], abs=1e-5)
    assert collision.find('origin').get('rpy') == '0 0 1.5708'


def test_a_link_can_opt_out_of_collision_altogether():
    """`none` removes a link's collisions; the fixture asks it of link_b."""
    link = next(lk for lk in _root().iter('link') if lk.get('name') == 'link_b')
    assert link.findall('collision') == []


def test_visuals_keep_their_meshes():
    """Simplifying what the physics sees never changes what a person sees."""
    link = next(lk for lk in _root().iter('link') if lk.get('name') == 'link_a')
    assert link.find('visual/geometry/mesh') is not None


def test_binary_and_ascii_stl_give_the_same_bounds(tmp_path):
    """
    The bounds reader handles both STL encodings.

    Upstream's meshes are binary; the fixture is ASCII so that it can be
    read in a diff. Same triangles, same six numbers.
    """
    import struct
    triangles = [((0.0, -0.01, 0.0), (0.1, 0.01, 0.0), (0.1, -0.01, 0.02)),
                 ((0.0, 0.01, 0.02), (0.1, 0.01, 0.0), (0.0, -0.01, 0.0))]
    blob = b'\0' * 80 + struct.pack('<I', len(triangles))
    for triangle in triangles:
        blob += struct.pack('<3f', 0.0, 0.0, 1.0)
        for vertex in triangle:
            blob += struct.pack('<3f', *vertex)
        blob += struct.pack('<H', 0)
    binary = tmp_path / 'toy_link_binary.stl'
    binary.write_bytes(blob)

    ascii_bounds = describing.stl_bounds(FIXTURES / 'assets' / 'toy_link.stl')
    binary_bounds = describing.stl_bounds(binary)
    for ours, theirs in zip(ascii_bounds, binary_bounds):
        assert ours == pytest.approx(theirs)
    assert ascii_bounds[0] == pytest.approx((0.0, -0.01, 0.0))
    assert ascii_bounds[1] == pytest.approx((0.1, 0.01, 0.02))


# -- refusing, with a reason --------------------------------------------

def _broken(tmp_path, mutate):
    """Write a copy of the toy profile with one thing wrong."""
    import yaml
    cfg = yaml.safe_load(TOY.read_text())
    mutate(cfg)
    path = tmp_path / 'broken.yaml'
    path.write_text(yaml.safe_dump(cfg))
    return path


def test_a_missing_description_says_how_to_get_it(tmp_path, monkeypatch):
    """
    No vendor URDF is a message about fetching, not a FileNotFoundError.

    This is the first thing a student on a fresh clone will see.
    """
    monkeypatch.setenv('THREEVN_VENDOR_DIR', str(tmp_path))
    with pytest.raises(describing.DescriptionUnavailable) as excinfo:
        describing.describe(TOY)
    assert 'make toy-fetch' in str(excinfo.value)


def test_a_pose_of_the_wrong_length_is_refused_before_anything_moves(tmp_path):
    """
    A three-number pose for a two-joint arm fails at DESCRIPTION time.

    The original failure -- "expected 5 joint positions, got 4" -- came
    from a running robot. The same mistake in a profile now stops the
    launch, with the pose named.
    """
    profile = _broken(
        tmp_path, lambda cfg: cfg['poses'].update(ready=[0.3, -0.3, 0.1]))
    with pytest.raises(describing.DescriptionUnavailable) as excinfo:
        describing.describe(profile)
    assert "'ready'" in str(excinfo.value)


def test_a_joint_upstream_does_not_have_is_refused_by_name(tmp_path):
    """A profile naming a joint the URDF lacks says which, and what exists."""
    profile = _broken(
        tmp_path, lambda cfg: cfg['arm'].update(joints=['j_a', 'j_c']))
    with pytest.raises(describing.DescriptionUnavailable) as excinfo:
        describing.describe(profile)
    assert "'j_c'" in str(excinfo.value) and 'j_b' in str(excinfo.value)


def test_a_vendor_description_cannot_be_prefixed():
    """Its frame names are upstream's; a prefix would invent robots."""
    with pytest.raises(describing.DescriptionUnavailable):
        describing.describe(TOY, prefix='arm_')


# -- and it is still a URDF ---------------------------------------------

@pytest.mark.parametrize('target', ['mock', 'gz', 'feetech'])
def test_the_result_parses_and_carries_its_semantics(target):
    """The overlaid description parses, and says what the profile says."""
    text = describing.describe(TOY, target=target)
    robot = URDF.from_xml_string(text)
    assert {'j_a', 'j_b', 'j_jaw'} <= set(robot.joint_map)

    semantics = describing.parse_semantics(text)
    assert semantics['arm_joints'] == ['j_a', 'j_b']
    assert semantics['tool_frame'] == 'tip'
    assert semantics['gripper'] == {'joint': 'j_jaw', 'open': 0.7,
                                    'closed': 0.0}
    assert semantics['poses'] == {'home': [0.0, 0.0], 'ready': [0.3, -0.3]}


def test_robot_facts_are_read_from_the_description():
    """What the integration tests are told matches what was described."""
    facts = describing.robot_facts(TOY)
    assert facts['kind'] == 'vendor_arm'
    assert facts['hardware'] == ['toy_arm']
    assert facts['arm_joints'] == ['j_a', 'j_b']
    assert facts['gripper_joint'] == 'j_jaw'
    assert facts['gripper_followers'] == []
    assert facts['limits']['j_b'] == (-0.5, 1.5)


def _self_reporting_toy(tmp_path):
    """Write the toy arm, with servos that measure their own load and temperature."""
    cfg = yaml.safe_load(TOY.read_text())
    cfg['servos']['toy']['feedback'] = [
        'position', 'velocity', 'load', 'voltage', 'temperature']
    path = tmp_path / 'toy_arm.yaml'
    path.write_text(yaml.safe_dump(cfg))
    return path


def _states(profile, target):
    root = ET.fromstring(describing.describe(profile, target=target))
    return {j.get('name'): [s.get('name') for s in j.findall('state_interface')]
            for j in _control(root).findall('joint')}


def test_a_servo_that_measures_its_load_gives_its_joint_an_effort_state(tmp_path):
    """
    Effort on every target, temperature only from real servos.

    Effort is there in simulation so the dashboard's strain check can be
    rehearsed before a servo is plugged in: the physics engine reports
    what a joint is applying. Nothing simulates a temperature, so no
    simulated target claims one.
    """
    toy = _self_reporting_toy(tmp_path)
    assert _states(toy, 'feetech')['j_b'] == \
        ['position', 'velocity', 'effort', 'temperature']
    for target in ('mock', 'gz'):
        assert _states(toy, target)['j_b'] == ['position', 'velocity', 'effort'], target


def test_a_servo_that_measures_nothing_gets_no_effort_state():
    """The fixture's servo lists no feedback: the interfaces are as they were."""
    for target in ('mock', 'gz', 'feetech'):
        assert _states(TOY, target)['j_b'] == ['position', 'velocity'], target


def test_full_load_is_the_joints_effort_limit(tmp_path):
    """
    The hardware is told what 100 % load is, and it is the joint's limit.

    Stall torque x derating, the same number as the URDF's <limit
    effort>, so load and effort-against-limit can never disagree.
    """
    toy = _self_reporting_toy(tmp_path)
    root = ET.fromstring(describing.describe(toy, target='feetech'))
    full = {j.get('name'): p.text
            for j in _control(root).findall('joint')
            for p in j.findall('param') if p.get('name') == 'full_load_effort'}
    assert {k: float(v) for k, v in full.items()} == \
        {'j_a': 1.0, 'j_b': 1.0, 'j_jaw': 1.0}
    limits = {j.get('name'): float(j.find('limit').get('effort'))
              for j in root.findall('joint') if j.find('limit') is not None}
    for name, value in full.items():
        assert float(value) == pytest.approx(limits[name])
    mock = ET.fromstring(describing.describe(toy, target='mock'))
    assert not [p for p in mock.iter('param') if p.get('name') == 'full_load_effort']


# -- a camera the upstream description does not have --------------------

CAMERA = {'parent': 'base_link', 'xyz': [0.2, 0.0, 0.7],
          'rpy': [0.0, 1.5707963, 0.0],
          'optical_rpy': [-1.5707963, 0.0, -1.5707963],
          'width': 640, 'height': 480, 'hfov_deg': 60.0,
          'update_rate': 5.0, 'topic': 'camera',
          'clip_near': 0.05, 'clip_far': 2.0}


def _with_camera(tmp_path, **changes):
    camera = dict(CAMERA, **changes)
    return _broken(tmp_path, lambda cfg: cfg.update(sensors={'camera': camera}))


@pytest.mark.parametrize('target', ['mock', 'gz', 'feetech'])
def test_the_camera_frames_are_there_on_every_target(tmp_path, target):
    """
    camera_link and camera_optical_frame exist whatever runs the arm.

    A node written against the simulator then finds the same frames on
    a bench, and the TF tree is one picture across every target.
    """
    robot = URDF.from_xml_string(
        describing.describe(_with_camera(tmp_path), target=target))
    assert robot.get_root() == 'world'
    assert robot.parent_map['camera_link'] == ('camera_link_joint', 'base_link')
    assert robot.parent_map['camera_optical_frame'] == (
        'camera_optical_frame_joint', 'camera_link')
    assert robot.joint_map['camera_link_joint'].origin.xyz == CAMERA['xyz']


def test_only_the_simulator_renders_the_camera(tmp_path):
    """The <sensor> is for gz; mock and hardware have nothing to render with."""
    profile = _with_camera(tmp_path)
    for target in ('mock', 'feetech'):
        root = ET.fromstring(describing.describe(profile, target=target))
        assert root.find('.//sensor') is None, target
    root = ET.fromstring(describing.describe(profile, target='gz'))
    sensor = root.find("gazebo[@reference='camera_link']/sensor")
    assert sensor is not None and sensor.get('type') == 'camera'
    assert float(sensor.findtext('camera/horizontal_fov')) == pytest.approx(
        math.radians(60.0), abs=1e-6)
    assert sensor.findtext('camera/image/width') == '640'
    assert sensor.findtext('update_rate') == '5.0'
    # The frame the image claims to be in is the OPTICAL one; naming the
    # body instead puts every detection ninety degrees off.
    assert sensor.findtext('gz_frame_id') == 'camera_optical_frame'


def test_a_camera_on_a_link_that_does_not_exist_is_refused(tmp_path):
    """A typo in the mount names the link, rather than floating a camera."""
    with pytest.raises(describing.DescriptionUnavailable) as excinfo:
        describing.describe(_with_camera(tmp_path, parent='base_lnk'))
    assert "'base_lnk'" in str(excinfo.value)


def test_no_camera_in_the_profile_means_no_camera():
    """The camera is the profile's to declare, not the overlay's to assume."""
    root = ET.fromstring(describing.describe(TOY, target='gz'))
    assert 'camera_link' not in {link.get('name') for link in root.iter('link')}


# -- what the real arm's setup adds, for its hardware target only --------

def _real_setup(cfg):
    """Give the toy what the real SO-101's profile records about its setup."""
    cfg['servos']['toy']['watch'] = {'supply_sag': 0.15, 'load': 0.9}
    cfg['joints']['j_jaw']['torque_limit'] = 500
    cfg['hardware']['feetech'].update(
        stop_margin_rad=0.1,
        resting={'pose': {'j_b': -0.7}, 'slack_rad': 0.05})
    cfg['fitted'] = {'clamp': {'measured': {'stops': {'j_a': [-0.8, 0.9]}}}}


def _joint_params(root):
    return {j.get('name'): {p.get('name'): p.text for p in j.findall('param')}
            for j in _control(root).findall('joint')}


def _hardware_params(root):
    return {p.get('name'): p.text for p in _control(root).find('hardware').findall('param')}


def test_a_measured_stop_narrows_the_hardwares_range_by_the_margin(tmp_path):
    """
    A part the description does not have keeps the real arm's goals inside.

    The clamp stops j_a at -0.8 and 0.9; the hardware is told to keep
    0.1 clear of both. Nothing above the seam sees the clamp, and the
    simulated arm, which has none, keeps its full range.
    """
    profile = _broken(tmp_path, _real_setup)
    real = _joint_params(_root_of(profile, 'feetech'))
    assert (real['j_a']['min_rad'], real['j_a']['max_rad']) == ('-0.7', '0.8')
    assert 'min_rad' not in real['j_b']
    for target in ('mock', 'gz'):
        assert all('min_rad' not in p for p in _joint_params(_root_of(profile, target)).values())


def test_robot_facts_say_where_a_goal_ends_and_how_fast_it_goes(tmp_path):
    """
    The integration tests expect of a target what its driver does there.

    Only the real arm's driver keeps clear of the clamp and caps the
    speed. The test that sends a joint past its limit expected the mock's
    answer from it, and failed from the day the cap came with nothing
    wrong with the arm. `limits` stays the description's on both.
    """
    def mutate(cfg):
        _real_setup(cfg)
        cfg['hardware']['feetech']['max_velocity'] = 0.5
    profile = _broken(tmp_path, mutate)
    real = describing.robot_facts(profile, target='feetech')
    mock = describing.robot_facts(profile, target='mock')
    assert real['goal_limits']['j_a'] == (-0.7, 0.8)
    assert real['goal_limits']['j_b'] == real['limits']['j_b']
    assert mock['goal_limits'] == {j: mock['limits'][j] for j in ('j_a', 'j_b', 'j_jaw')}
    assert real['limits']['j_a'] == mock['limits']['j_a']
    assert (real['goal_speed'], mock['goal_speed']) == (0.5, None)


def test_a_goal_to_our_own_gripper_ends_at_its_travel():
    """The command range counts too: the finger's travel, inside its hard stops."""
    facts = describing.robot_facts('threevn_arm_v1')
    finger = facts['gripper_joint']
    lower, upper = facts['limits'][finger]
    closed, opened = facts['goal_limits'][finger]
    assert (closed, opened) == (facts['gripper']['closed'], facts['gripper']['open'])
    assert lower < closed < opened < upper


def test_stops_that_leave_no_range_are_refused(tmp_path):
    """A margin wider than the gap between the stops is a profile error."""
    def mutate(cfg):
        _real_setup(cfg)
        cfg['fitted']['clamp']['measured']['stops']['j_a'] = [0.0, 0.15]
    with pytest.raises(describing.DescriptionUnavailable, match='no range'):
        describing.describe(_broken(tmp_path, mutate), target='feetech')


def test_the_real_arms_rest_widens_its_limit_and_only_for_the_real_arm(tmp_path):
    """
    A folded arm lying past a limit can still be started.

    The toy's j_b rests at -0.7, past its -0.5 limit: the feetech
    description's limit becomes the rest less its slack, so the joint
    limiter does not take the arm's controller out of service the moment
    it starts. The simulator keeps upstream's -0.5, and the upper limit,
    which the rest is nowhere near, is untouched.
    """
    profile = _broken(tmp_path, _real_setup)
    cfg = describing.load_profile(profile)
    assert describing.resting_limits(cfg, 'feetech') == {'j_b': pytest.approx((-0.75, -0.65))}
    assert describing.resting_limits(cfg, 'gz') == {}

    def limit(target):
        joint = _root_of(profile, target).find("joint[@name='j_b']/limit")
        return float(joint.get('lower')), float(joint.get('upper'))
    assert limit('feetech') == (-0.75, 1.5)
    assert limit('gz') == limit('mock') == (-0.5, 1.5)


def test_the_arms_own_range_replaces_upstreams_for_every_target(tmp_path):
    """
    An arm's own range replaces upstream's limit, for every target.

    `range_rad` is where THIS arm turns a joint: the SO-101 follower's
    wrist roll, its gripper a quarter turn round on the roll's horn. Every
    target gets it, so an application meets the same limits in simulation
    as on the arm.
    """
    profile = _broken(tmp_path, lambda cfg: cfg['joints']['j_b'].update(range_rad=[-0.4, 1.9]))
    for target in ('mock', 'gz', 'feetech'):
        limit = _root_of(profile, target).find("joint[@name='j_b']/limit")
        assert (float(limit.get('lower')), float(limit.get('upper'))) == \
            pytest.approx((-0.4, 1.9)), target
    command = _control(_root_of(profile, 'feetech')).find("joint[@name='j_b']/command_interface")
    assert {p.get('name'): float(p.text) for p in command.findall('param')} == \
        pytest.approx({'min': -0.4, 'max': 1.9})


def test_a_range_past_the_servos_turn_is_refused(tmp_path):
    """A range set for one zero and kept after the zero moved runs past the servo."""
    # j_b: zero 2100, direction -1, so its servo turns -3.06..+3.22 rad.
    profile = _broken(tmp_path, lambda cfg: cfg['joints']['j_b'].update(range_rad=[-0.4, 4.0]))
    with pytest.raises(describing.DescriptionUnavailable) as excinfo:
        describing.describe(profile, target='mock')
    assert 'past its servo' in str(excinfo.value)


def test_the_servos_own_stop_thresholds_reach_the_hardware(tmp_path):
    """`servos.<model>.watch` becomes watch_* parameters; nothing else does."""
    profile = _broken(tmp_path, _real_setup)
    params = _hardware_params(_root_of(profile, 'feetech'))
    assert params['watch_supply_sag'] == '0.15' and params['watch_load'] == '0.9'
    # What describe() reads itself is not passed on as a parameter.
    assert 'stop_margin_rad' not in params and 'resting' not in params


def test_only_the_gripper_may_stall_and_it_squeezes_at_its_own_limit(tmp_path):
    """The jaw closes on things; a stall there is its job, not a fault."""
    real = _joint_params(_root_of(_broken(tmp_path, _real_setup), 'feetech'))
    assert real['j_jaw']['stall_ok'] == 'true'
    assert real['j_jaw']['torque_limit'] == '500'
    assert 'stall_ok' not in real['j_a'] and 'torque_limit' not in real['j_a']


def test_servos_that_disagree_on_when_to_stop_are_refused(tmp_path):
    """One arm has one set of thresholds; two would mean one is ignored."""
    def mutate(cfg):
        _real_setup(cfg)
        cfg['servos']['other'] = dict(cfg['servos']['toy'], watch={'load': 0.5})
        cfg['joints']['j_b']['servo'] = 'other'
    with pytest.raises(describing.DescriptionUnavailable, match='disagree'):
        describing.describe(_broken(tmp_path, mutate), target='feetech')


def _root_of(profile, target):
    return ET.fromstring(describing.describe(profile, target=target))
