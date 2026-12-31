"""
The browser lab: the SO-101 in a page, driven like the real one.

Imported by build_site.py. This module knows how to turn three things
the repository already has into what a browser can draw and drive:

  * the upstream URDF in vendor/so101/ -- links, joints, origins, axes
    and position limits, unmodified
  * the robot's profile, so101_follower.yaml -- which joints are the arm,
    the named poses, the jaw's open and closed, the servos' ids and
    calibration, and the datasheet the effort and speed limits are
    derived from
  * the teleop, threevn_control/teleop.py -- its jog steps, so the lab's
    keys move the arm exactly as far as `make drive` does

and nothing else. The lab names no joint, no limit and no pose of its
own: the same rule as the teleop, which asks the running robot for its
joints rather than keeping a list. If upstream moves a limit or the
profile adds a pose, the lab follows on the next `make site`.

What it is NOT is a simulator. There is no gravity, no inertia, no
contact force: joints move at their derated speed limit towards the last
target they were given, which is what a position-controlled servo does
when nothing is in its way. It is the kinematic half of `make play`,
and the lab page says so. Gazebo, on your own machine, is the other half.

Lessons ask for it with a `lab:` block -- a short brief and a list of
tasks, each with a `check` the page evaluates as the arm moves. Checks
are validated here against the profile, so a task naming a joint or a
pose the robot does not have fails `make course-check`, the same as a
step naming a Make target that does not exist.
"""

import ast
import hashlib
import json
import math
import numbers
import os
import pathlib
import re
import shutil
import struct
import subprocess
import xml.etree.ElementTree as ET

import yaml

#: Where the three inputs live, relative to the repository root.
PROFILE = 'src/threevn_robot_description/config/so101_follower.yaml'
VENDOR = 'vendor'
TELEOP = 'src/threevn_control/threevn_control/teleop.py'
THREE = 'vendor/three'
#: The page's own script: a real file, not a string in this module,
#: because it is a program rather than a sprinkle.
LAB_JS = 'lab/lab.js'
# The real arm over Web Serial: loaded by lab.js only when it is opened.
LAB_SERIAL = 'lab/serial.js'
# The recorder's picture encoder, a worker: off the real arm's thread.
LAB_CAPTURE = 'lab/capture.js'
#: The real chess board, in the page the chess app opens (lab.html?board=real).
LAB_BOARD = 'lab/board.js'
THREE_FILES = ('three.module.min.js', 'OrbitControls.js')
#: three.js's MIT licence, fetched and pinned with it. MIT's one condition
#: is that the permission notice travels with every copy, and neither
#: served file carries it in full, so it is served beside them.
THREE_LICENSE = 'LICENSE'
#: The Apache License 2.0 text, which the repacked meshes are under. The
#: project's own LICENSE is that text, so it is the copy that ships.
APACHE_LICENSE = 'LICENSE'

#: How a teleop jog and a home are timed. In teleop.py these are the
#: defaults of `_send_arm(seconds=0.35)` and the 2.0 in `_on_home`,
#: arguments rather than constants, so they are restated here.
JOG_SECONDS = 0.35
HOME_SECONDS = 2.0

#: What a `check` may say. Every key in a check must hold at the same
#: moment for the task to be done; once done it stays done.
CHECK_KEYS = {
    'joint': 'a joint the robot has; with one of at, above, below',
    'at': 'upper or lower: the joint is on that limit',
    'above': 'radians: the joint is past this, upwards',
    'below': 'radians: the joint is past this, downwards',
    'pose': 'a named pose from the profile: the arm is in it and still',
    'tool': 'x_above, x_below, y_above, y_below, z_above, z_below: metres, '
            'the tool frame in the base frame',
    'contact': 'true: some part of the arm is into the bench',
    'step': '1 to the number of jog steps: the teleop step size selected',
    'view': 'frames, states, tf or bus: that view is open',
    'did': 'home, jog, no-base, record, replay or kept-clear: it happened',
    'taken_off': 'a fitted part: the reader has taken it off the arm in the view',
}
VIEWS = ('frames', 'states', 'tf', 'bus', 'dataset')

#: What a lesson's simulation can show. A stage's `scene: adds:` names the
#: ones it introduces, and every later stage keeps them, so the world
#: around the arm grows with the course. The Lab tab shows all of them.
FEATURES = {
    'sliders': 'the joints panel: a slider and an angle per joint, and the named poses',
    'frames': 'each joint\'s own axes, and the ring on the selected joint',
    'states': 'the inspector\'s /joint_states view',
    'tf': 'the inspector\'s tf view, the tool frame in the base frame',
    'teleop': 'the keys of make drive, and the same as buttons: jog, step, base',
    'bench': 'contact with the bench, shown in red',
    'record': 'record and replay of the arm\'s setpoints',
    'bus': 'the inspector\'s servo bus view, the packet on the wire',
    'clamp': 'the table clamp the real arm is fitted with, under and beside its base: the '
             'base turns only as far as the clamp lets the shoulder',
    'wrist_cam': 'the wrist camera the real arm is fitted with: upstream\'s camera mount in '
                 'place of the gripper\'s body, and the camera\'s picture inset in the view',
    'cube': 'a cube on the bench to reach for',
    'camera': 'an overhead camera, and its picture inset in the view',
    'dataset': 'the inspector\'s dataset view: a recording as episode rows',
    'sort': 'blocks of two colours, a tray at each side and a prompt saying which '
            'goes where; the jaw picks up a block it closes on',
}
#: Features for a stage's finished scene, not the Lab page.
FINAL_ONLY = ('sort',)
#: Features that are parts fitted to the real robot, each drawn from the
#: profile's `fitted:` block of the same name. A lesson fits one with
#: `lab: fits: [...]`, and like a part bolted on, it stays: that lesson's
#: scene and every later one has it (the reader can take it off in the
#: view, as they could the real one).
FITTED = ('clamp', 'wrist_cam')
#: The trays a `sort` prompt may send a colour to, and the colours.
SIDES = ('left', 'right')
COLOURS = ('red', 'blue')
INSPECTOR = ('states', 'tf', 'bus', 'dataset')


def task_needs(check):
    """
    The features a check needs from its lesson's scene, as alternatives:
    a list of tuples, each met by any one feature in it.
    """
    needs = []
    if any(k in check for k in ('joint', 'tool')):
        needs.append(('sliders', 'teleop'))
    if 'pose' in check:
        needs.append(('sliders',))
    if 'contact' in check:
        needs.append(('bench',))
    if 'step' in check:
        needs.append(('teleop',))
    view = check.get('view')
    if isinstance(view, str) and view in VIEWS:
        needs.append((view,))
    did = check.get('did')
    if did == 'home':
        needs.append(('sliders',))
    elif did in ('jog', 'no-base'):
        needs.append(('teleop',))
    elif did in ('record', 'replay'):
        needs.append(('record',))
    elif did == 'kept-clear':
        needs.append(tuple(n for n in FITTED if n != 'clamp'))
    off = check.get('taken_off')
    if isinstance(off, str) and off in FITTED:
        needs.append((off,))
    return needs


def validate_scene(where, scene):
    """Problems with a stage's `scene:` block."""
    if not isinstance(scene, dict):
        return [f'{where}: `scene` is a mapping with `adds` and `caption`']
    errors = []
    adds = scene.get('adds', [])
    if not isinstance(adds, list):
        errors.append(f'{where}: scene `adds` is a list of features')
        adds = []
    for name in adds:
        if name not in FEATURES:
            errors.append(f'{where}: scene feature {name!r} is not one the lab has '
                          f'(it has: {", ".join(FEATURES)})')
    if not isinstance(scene.get('caption'), str) or not scene['caption'].strip():
        errors.append(f'{where}: scene has no `caption`, which a lesson without '
                      f'tasks shows under its simulation')
    final = scene.get('final', [])
    if not isinstance(final, list):
        errors.append(f'{where}: scene `final` is a list of features')
        final = []
    if final and (not isinstance(scene.get('final_caption'), str)
                  or not scene['final_caption'].strip()):
        errors.append(f'{where}: a scene with `final` features needs a `final_caption`, '
                      f'which the stage\'s page and the front page show instead')
    for name in final:
        if name not in FEATURES:
            errors.append(f'{where}: scene final feature {name!r} is not one the lab has')
    prompts = scene.get('prompts')
    if 'sort' in list(adds) + list(final):
        if not isinstance(prompts, list) or not prompts:
            errors.append(f'{where}: a scene with `sort` needs `prompts`, each with '
                          f'`say` and a tray ({", ".join(SIDES)}) per colour '
                          f'({", ".join(COLOURS)})')
            prompts = []
        for i, prompt in enumerate(prompts):
            if (not isinstance(prompt, dict) or not isinstance(prompt.get('say'), str)
                    or any(prompt.get(c) not in SIDES for c in COLOURS)
                    or set(prompt) - {'say', *COLOURS}):
                errors.append(f'{where}: prompt {i + 1} is `say:` plus '
                              f'{" and ".join(f"`{c}:`" for c in COLOURS)}, each '
                              f'{" or ".join(SIDES)}')
    elif prompts is not None:
        errors.append(f'{where}: scene `prompts` are only for a scene with `sort`')
    return errors


def lesson_fits(lesson):
    """The parts a lesson fits (its `lab: fits:`), which stay from then on."""
    lab = lesson.get('lab') if isinstance(lesson.get('lab'), dict) else {}
    fits = lab.get('fits')
    return [n for n in fits if n in FITTED] if isinstance(fits, list) else []


def scenes(view):
    """
    Every lesson's scene, as {lesson id: (features, caption)}: what the
    stages up to and including its own have added, the parts fitted by
    any lesson up to and including it, plus what the lesson's own
    `lab: scene:` adds. The caption is its stage's, or the nearest
    earlier stage's that has one.
    """
    have, caption, out = [], '', {}
    for stage in view:
        scene = stage.get('scene') if isinstance(stage.get('scene'), dict) else {}
        for name in scene.get('adds') or []:
            if name in FEATURES and name not in have:
                have.append(name)
        caption = scene.get('caption') or caption
        for lesson in stage['lessons']:
            for name in lesson_fits(lesson):
                if name not in have:
                    have.append(name)
            own = (lesson.get('lab') or {}).get('scene') if isinstance(lesson.get('lab'), dict) else None
            extra = [n for n in (own or []) if n in FEATURES and n not in have]
            out[lesson['id']] = (have + extra, caption)
    return out
def stage_scenes(view):
    """
    Every stage's finished scene, as {stage id: (features, caption)}: what
    the stages up to and including it have added, plus its `final:`
    features, which only its finished version shows (its own page and the
    front page), never its lessons.
    """
    have, caption, out = [], '', {}
    for stage in view:
        scene = stage.get('scene') if isinstance(stage.get('scene'), dict) else {}
        for name in scene.get('adds') or []:
            if name in FEATURES and name not in have:
                have.append(name)
        # A part a lesson fitted is on the arm when the stage ends.
        for lesson in stage['lessons']:
            for name in lesson_fits(lesson):
                if name not in have:
                    have.append(name)
        caption = scene.get('caption') or caption
        final = [n for n in scene.get('final') or [] if n in FEATURES and n not in have]
        shown = scene.get('final_caption') if final else None
        out[stage['id']] = ([n for n in FEATURES if n in have + final], shown or caption)
    return out


def sort_prompts(view):
    """The prompts of the scene that has `sort`, for lab.json."""
    for stage in view:
        scene = stage.get('scene') if isinstance(stage.get('scene'), dict) else {}
        if scene.get('prompts'):
            return scene['prompts']
    return []


EVENTS = ('home', 'jog', 'no-base', 'record', 'replay', 'kept-clear')
TOOL_KEYS = ('x_above', 'x_below', 'y_above', 'y_below', 'z_above', 'z_below')


# ------------------------------------------------------------------ inputs

#: Where robot profiles live; course/course.yaml's `robot: profile:` names one.
PROFILES = 'src/threevn_robot_description/config'


def profile_path(root):
    """
    The course's robot profile: course.yaml's `robot: profile:`, so the lab
    is whichever robot the course is taught on, not the SO-101 by name.
    PROFILE is the fallback for a course file that does not say.
    """
    root = pathlib.Path(root)
    course = root / 'course' / 'course.yaml'
    try:
        name = (yaml.safe_load(course.read_text()) or {}).get('robot', {}).get('profile')
    except (OSError, yaml.YAMLError, AttributeError):
        name = None
    return root / (f'{PROFILES}/{name}.yaml' if name else PROFILE)


def load_profile(root):
    """The robot's profile, or None if this checkout does not have it."""
    path = profile_path(root)
    if not path.exists():
        return None
    return yaml.safe_load(path.read_text())


def mesh_path(urdf_dir, filename):
    """
    A mesh a URDF names, as a path on disk: `assets/x.stl` beside the URDF
    (the SO-101's form), or `package://pkg/meshes/x.stl`, looked for under
    the URDF's folder and its parent, by its path after the package name
    and then by its name alone.
    """
    if filename.startswith('package://'):
        rest = filename[len('package://'):].split('/', 1)[-1]
        for candidate in (urdf_dir / rest, urdf_dir.parent / rest,
                          urdf_dir / pathlib.PurePosixPath(rest).name):
            if candidate.exists():
                return candidate
        return urdf_dir / rest
    if filename.startswith('file://'):
        return pathlib.Path(filename[len('file://'):])
    return urdf_dir / filename


def jog_steps(root):
    """
    The teleop's JOG_STEPS, read out of its source without importing it.

    teleop.py imports rclpy, which the site build does not have, so the
    tuple is parsed rather than imported. A missing or renamed constant
    is an error, not a default: a default here would be a second copy of
    the teleop's decision that silently stops matching it.
    """
    source = (pathlib.Path(root) / TELEOP).read_text()
    for node in ast.parse(source).body:
        if (isinstance(node, ast.Assign) and len(node.targets) == 1
                and getattr(node.targets[0], 'id', None) == 'JOG_STEPS'):
            return [float(v) for v in ast.literal_eval(node.value)]
    raise ValueError(f'{TELEOP} no longer defines JOG_STEPS')


def derived_limits(profile, joint):
    """
    (effort, velocity) for a joint, from its servo's datasheet.

    The same arithmetic as describe.joint_limits_for(), which the site
    build cannot import (it needs ament and xacro). If the two ever
    disagree, the lab moves the arm at a speed the robot does not.
    """
    spec = (profile.get('joints') or {}).get(joint)
    if not spec:
        return None
    servo = profile['servos'][spec['servo']]
    derate = profile['limit_derate']
    return (round(servo['stall_torque_nm'] * derate['effort'], 4),
            round(servo['no_load_speed_rads'] * derate['velocity'], 4))


def _floats(text, count=3):
    values = [float(v) for v in (text or '').split()]
    return values if len(values) == count else [0.0] * count


def parse_urdf(text):
    """Links with their visuals, and joints, from a URDF as written."""
    root = ET.fromstring(text)
    colours = {}
    for material in root.findall('material'):
        colour = material.find('color')
        if colour is not None:
            colours[material.get('name')] = _floats(colour.get('rgba'), 4)
    links = {}
    for link in root.findall('link'):
        visuals = []
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                continue
            origin = visual.find('origin')
            material = visual.find('material')
            rgba = [0.6, 0.6, 0.6, 1.0]
            if material is not None:
                inline_colour = material.find('color')
                rgba = (_floats(inline_colour.get('rgba'), 4) if inline_colour is not None
                        else colours.get(material.get('name'), rgba))
            scale = _floats(mesh.get('scale'), 3) if mesh.get('scale') else [1.0, 1.0, 1.0]
            visuals.append({
                'mesh': pathlib.PurePosixPath(mesh.get('filename')).stem,
                'file': mesh.get('filename'),
                'xyz': _floats(origin.get('xyz')) if origin is not None else [0.0] * 3,
                'rpy': _floats(origin.get('rpy')) if origin is not None else [0.0] * 3,
                'scale': scale,
                'rgba': rgba,
                'material': material.get('name') if material is not None else '',
            })
        links[link.get('name')] = {'visuals': visuals}
    joints = []
    for joint in root.findall('joint'):
        origin = joint.find('origin')
        axis = joint.find('axis')
        limit = joint.find('limit')
        entry = {
            'name': joint.get('name'),
            'type': joint.get('type'),
            'parent': joint.find('parent').get('link'),
            'child': joint.find('child').get('link'),
            'xyz': _floats(origin.get('xyz')) if origin is not None else [0.0] * 3,
            'rpy': _floats(origin.get('rpy')) if origin is not None else [0.0] * 3,
            'axis': _floats(axis.get('xyz')) if axis is not None else [1.0, 0.0, 0.0],
        }
        if limit is not None:
            for key in ('lower', 'upper', 'effort', 'velocity'):
                if limit.get(key) is not None:
                    entry[key] = float(limit.get(key))
        joints.append(entry)
    return links, joints


def profile_calibration(profile):
    """{'provenance': 'measured', 'date': ...} if the profile's
    `calibration:` block says its servo numbers were measured, else None.
    Anything else -- assumed, missing, a typo -- is not measured."""
    block = profile.get('calibration')
    if not isinstance(block, dict) or block.get('provenance') != 'measured':
        return None
    return {'provenance': 'measured', 'date': str(block.get('date', ''))}


def arm_ranges(profile, joints):
    """
    parse_urdf's `joints`, each with THIS arm's range where the profile
    gives one (`range_rad` in its `joints:` block), as describe.py and
    arm/so101_bus.py give it: upstream's description is upstream's arm,
    and this one's wrist roll turns -97..+250 deg, not -157..+163.
    """
    calibration = (profile or {}).get('joints') or {}
    for joint in joints:
        spec = calibration.get(joint['name'])
        if isinstance(spec, dict) and spec.get('range_rad') is not None and 'lower' in joint:
            joint['lower'], joint['upper'] = (float(v) for v in spec['range_rad'])
    return joints


def validate_ranges(profile):
    """
    Each `range_rad` of the profile's `joints:` block: [lower, upper]
    radians, inside its servo's one turn through its zero. Problems as
    strings. A zero moved since the range was set leaves it past the servo.
    """
    errors = []
    servos = (profile or {}).get('servos') or {}
    for name, spec in ((profile or {}).get('joints') or {}).items():
        if not isinstance(spec, dict) or spec.get('range_rad') is None:
            continue
        where, ends = f'profile joint {name!r}', spec['range_rad']
        if not (isinstance(ends, list) and len(ends) == 2 and all(_number(v) for v in ends)
                and ends[0] < ends[1]):
            errors.append(f'{where}: `range_rad` is [lower, upper] radians, lower first')
            continue
        counts = int((servos.get(spec.get('servo')) or {}).get('resolution_counts', 4096))
        if not (isinstance(spec.get('zero_count'), int) and spec.get('direction') in (1, -1)):
            continue
        per = 2 * math.pi / counts
        turn = sorted(spec['direction'] * (c - spec['zero_count']) * per for c in (0, counts - 1))
        if ends[0] < turn[0] - per or ends[1] > turn[1] + per:
            errors.append(f'{where}: `range_rad` {ends} runs past its servo, whose counts 0..'
                          f'{counts - 1} through zero {spec["zero_count"]} are {turn[0]:+.4f}..'
                          f'{turn[1]:+.4f} rad: a new zero needs a new range')
    return errors


def robot_model(root, profile):
    """
    Everything the page needs to draw and drive the robot, as one dict.

    Joint limits are upstream's positions with effort and velocity
    replaced from the datasheet, and this arm's own range where the
    profile gives one (`range_rad`), which is what describe.py does to the
    description that runs; the world anchor is the profile's bench clamp.
    """
    description = profile['description']
    urdf = pathlib.Path(root) / VENDOR / description['urdf']
    links, joints = parse_urdf(urdf.read_text())
    arm_ranges(profile, joints)
    for joint in joints:
        derived = derived_limits(profile, joint['name'])
        if derived and joint['type'] in ('revolute', 'prismatic'):
            joint['effort'], joint['velocity'] = derived
    anchor = description.get('anchor')
    if anchor:
        links.setdefault(anchor['parent'], {'visuals': []})
        joints.insert(0, {
            'name': f'{anchor["parent"]}_to_{anchor["child"]}', 'type': 'fixed',
            'parent': anchor['parent'], 'child': anchor['child'],
            'xyz': [float(v) for v in anchor.get('xyz', [0, 0, 0])],
            'rpy': [float(v) for v in anchor.get('rpy', [0, 0, 0])],
            'axis': [0.0, 0.0, 0.0]})
    children = {j['child'] for j in joints}
    roots = [name for name in links if name not in children]
    servos = profile.get('servos') or {}
    servo_name = next(iter(servos), '')
    return {
        'name': profile['meta']['display_name'],
        'profile': profile['meta']['model'],
        'source': description.get('source', ''),
        'licence': description.get('licence', ''),
        'root': roots[0] if roots else 'world',
        'links': links,
        'joints': joints,
        'arm': {key: profile['arm'][key] for key in ('joints', 'base_frame', 'tool_frame')},
        'gripper': {'joint': profile['gripper']['joint'],
                    'open': float(profile['gripper']['open']),
                    'closed': float(profile['gripper']['closed'])},
        'poses': {name: [float(v) for v in pose] for name, pose in profile['poses'].items()},
        # Bus servos, for the servo bus view: only joints the profile gives
        # an id, zero count and direction. A robot without them has no view.
        # torque_limit and p_gain, where the profile sets them, are what the
        # Arm panel writes to a servo's RAM at arming, as the ROS hardware
        # interface and arm/so101_bus.py do.
        'servos': {name: {key: spec[key] for key in
                          ('id', 'zero_count', 'direction', 'torque_limit', 'p_gain') if key in spec}
                   for name, spec in (profile.get('joints') or {}).items()
                   if isinstance(spec, dict) and all(k in spec for k in ('id', 'zero_count', 'direction'))},
        'counts_per_turn': int((servos.get(servo_name) or {}).get('resolution_counts', 4096)),
        # Whether the servos' numbers above were measured on an arm (the
        # profile's `calibration:` block), and when. The Arm panel offers
        # measured numbers as a starting calibration, on a press; assumed
        # ones it never drives on. None unless it says measured.
        'calibration': profile_calibration(profile),
        # The real bus, for the Lab page's Arm panel: only a profile with a
        # Feetech hardware block. The page drives it only with a
        # calibration measured in the page, or one it took from a profile
        # that says measured.
        'bus': ({'baud': int(((profile.get('hardware') or {}).get('feetech') or {}).get('baud', 1000000))}
                if ((profile.get('hardware') or {}).get('feetech')) else None),
        'servo': servo_name.upper(),
        # What the Arm panel holds the real arm on: the servo's `watch:`
        # block (supply sag, temperature, sustained load), or none.
        'watch': {key: float(value) for key, value in
                  ((servos.get(servo_name) or {}).get('watch') or {}).items()},
        # The profile's optional lab: block (start_pose, direct_joints).
        'lab': profile.get('lab') or {},
        # Parts fitted to the real robot that the description does not
        # have (the SO-101's table clamp), each with where it stops the arm
        # once build_lab() has worked that out. A lesson's scene shows one
        # only once a lesson has fitted it (`lab: fits:`).
        'fitted': fitted_parts(profile),
        # The overhead camera's pose and lens, from the profile that the
        # simulator's camera is built from, so the lab's inset and the
        # simulated picture cannot drift apart. Only what the lab uses
        # (not the Gazebo topic or rates); absent when the profile has no
        # camera, and the lab then computes a pose from the arm.
        **({'camera': {key: camera[key] for key in
                       ('parent', 'xyz', 'rpy', 'hfov_deg', 'width', 'height')}}
           if (camera := (profile.get('sensors') or {}).get('camera'))
           and all(k in camera for k in ('parent', 'xyz', 'rpy', 'hfov_deg', 'width', 'height'))
           else {}),
    }


# ------------------------------------------------------------ fitted parts
#
# A part fitted to the real robot that its description does not have:
# the profile's `fitted:` block. The SO-101's is the table clamp it is
# mounted with. A part is a few vertical prisms (an outline, extruded
# between two heights) in its own frame, in millimetres, measured off the
# printed part; where it sits on the robot is a position and a turn in
# its parent link's frame.
#
# A part fixed beside a joint can stop it, as the clamp stops the base.
# Where is found here, from the geometry, not typed: each point on the
# surface of the link the joint turns travels a circle about the joint's
# axis, and the first place that circle crosses an edge of the part is
# where that point meets it. The nearest such crossing, either way, is
# the joint's stop. The profile also says where the real arm stopped,
# measured; the two must agree, or `make site` fails and says by how much.

#: Metres between points spread across each triangle of the moving link.
#: Vertices alone are not enough: a broad flat face has its corners far
#: apart, and an edge of the part can pass through it with none inside.
SURFACE_STEP = 0.0015
#: Points in the same cell of this size, metres, count once: the first
#: one is kept, where it is. Snapping them to the cell would move a
#: grazing contact by degrees.
SURFACE_GRID = 0.0005
#: What the profile's `placement:` may say about where the part sits:
#: measured on the robot, fitted to measured stops, or assumed.
PLACEMENTS = ('measured', 'fitted', 'assumed')


def _rpy_matrix(rpy):
    """URDF roll, pitch, yaw as a rotation matrix: Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def _turn(m, v):
    return tuple(m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2] for i in range(3))


def _inside(outline, x, y):
    """Whether (x, y) is inside a polygon: the even-odd rule, as lab.js has it."""
    hit = False
    for i, (x1, y1) in enumerate(outline):
        x2, y2 = outline[(i + 1) % len(outline)]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            hit = not hit
    return hit


def _pairs(value, count=None):
    return (isinstance(value, list) and (count is None or len(value) == count)
            and all(_number(v) for v in value))


def validate_fitted(profile):
    """Problems with the profile's `fitted:` block, as strings."""
    block = (profile or {}).get('fitted')
    if block is None:
        return []
    if not isinstance(block, dict):
        return ['profile: `fitted` maps a part\'s name to the part']
    errors = []
    for name, part in block.items():
        where = f'profile fitted part {name!r}'
        if name not in FITTED:
            errors.append(f'{where}: the lab draws only {", ".join(FITTED)}')
        if not isinstance(part, dict):
            errors.append(f'{where}: is a mapping')
            continue
        for key in ('title', 'parent'):
            if not isinstance(part.get(key), str) or not part[key].strip():
                errors.append(f'{where}: has no `{key}`')
        if 'mesh' in part:
            errors += _validate_mesh_part(where, part)
            continue
        if not _pairs(part.get('at_mm'), 3):
            errors.append(f'{where}: `at_mm` is [x, y, z], millimetres in its parent link')
        if not _number(part.get('yaw_deg')):
            errors.append(f'{where}: `yaw_deg` is its turn about the parent\'s z, degrees')
        if part.get('placement') not in PLACEMENTS:
            errors.append(f'{where}: `placement` is one of {", ".join(PLACEMENTS)}: '
                          f'where it sits must say how that is known')
        shapes = part.get('shapes')
        if not isinstance(shapes, list) or not shapes:
            errors.append(f'{where}: has no `shapes`')
            shapes = []
        for i, shape in enumerate(shapes, 1):
            swhere = f'{where} shape {i}'
            if not isinstance(shape, dict) or not isinstance(shape.get('name'), str):
                errors.append(f'{swhere}: needs a `name`')
                continue
            z = shape.get('z_mm')
            if not _pairs(z, 2) or not z[0] < z[1]:
                errors.append(f'{swhere} ({shape["name"]}): `z_mm` is [bottom, top], bottom lower')
            outline = shape.get('outline_mm')
            if (not isinstance(outline, list) or len(outline) < 3
                    or not all(_pairs(p, 2) for p in outline)):
                errors.append(f'{swhere} ({shape["name"]}): `outline_mm` is three or more [x, y]')
        measured = part.get('measured')
        if measured is not None and not isinstance(measured, dict):
            errors.append(f'{where}: `measured` is a mapping: stops, date, record, within_deg')
        elif measured is not None:
            stops = measured.get('stops')
            if not isinstance(stops, dict) or not stops:
                errors.append(f'{where}: `measured` needs `stops`, joint: [lower, upper] radians')
                stops = {}
            for joint, pair in stops.items():
                if not _pairs(pair, 2) or not pair[0] < pair[1]:
                    errors.append(f'{where}: measured stops of {joint} are [lower, upper] radians')
            if not _number(measured.get('within_deg')) or measured['within_deg'] <= 0:
                errors.append(f'{where}: `measured` needs `within_deg`, how far the lab may '
                              f'stop from the real arm')
    return errors


def _validate_mesh_part(where, part):
    """
    Problems with a fitted part that is a mesh in place of one of the
    description's (the wrist camera mount, which replaces the gripper's
    body), as strings.
    """
    errors = []
    if not isinstance(part.get('replaces'), str) or not part['replaces'].strip():
        errors.append(f'{where}: `replaces` names the description\'s mesh it takes the place of')
    mesh = part.get('mesh')
    if not isinstance(mesh, dict):
        return errors + [f'{where}: `mesh` is a mapping: file, sha256, scale']
    if not isinstance(mesh.get('file'), str) or not mesh['file'].startswith(VENDOR + '/'):
        errors.append(f'{where}: mesh `file` is a fetched file under {VENDOR}/, never a committed one')
    if not isinstance(mesh.get('sha256'), str) or not re.fullmatch(r'[0-9a-f]{64}', mesh['sha256']):
        errors.append(f'{where}: mesh `sha256` is the fetched file\'s checksum')
    if not _number(mesh.get('scale')) or mesh['scale'] <= 0:
        errors.append(f'{where}: mesh `scale` turns its units into metres')
    if part.get('placement') not in PLACEMENTS:
        errors.append(f'{where}: `placement` is one of {", ".join(PLACEMENTS)}: '
                      f'where it sits must say how that is known')
    camera = part.get('camera')
    if camera is not None:
        if not isinstance(camera, dict):
            return errors + [f'{where}: `camera` is a mapping']
        for key in ('at_mm', 'look', 'up'):
            if not _pairs(camera.get(key), 3):
                errors.append(f'{where}: camera `{key}` is [x, y, z] in the mesh\'s own frame')
        if _pairs(camera.get('look'), 3) and _pairs(camera.get('up'), 3):
            look, up = camera['look'], camera['up']
            cross = [look[1] * up[2] - look[2] * up[1], look[2] * up[0] - look[0] * up[2],
                     look[0] * up[1] - look[1] * up[0]]
            if math.hypot(*cross) < 1e-3:
                errors.append(f'{where}: camera `look` and `up` cannot point the same way')
        if not _number(camera.get('hfov_deg')) or not 10 <= camera['hfov_deg'] <= 170:
            errors.append(f'{where}: camera `hfov_deg` is its field of view across, degrees')
        for key in ('width', 'height'):
            if not isinstance(camera.get(key), int) or camera[key] <= 0:
                errors.append(f'{where}: camera `{key}` is its picture\'s size, pixels')
    clear = part.get('keep_clear')
    if clear is not None:
        if not isinstance(clear, dict):
            return errors + [f'{where}: `keep_clear` is a mapping: of, clearance_mm, provenance']
        if not (isinstance(clear.get('of'), list) and clear['of']
                and all(isinstance(n, str) and n for n in clear['of'])):
            errors.append(f'{where}: keep_clear `of` lists the links the part must keep clear of')
        if not _number(clear.get('clearance_mm')) or not 0.5 <= clear['clearance_mm'] <= 20:
            errors.append(f'{where}: keep_clear `clearance_mm` is how far away, 0.5 to 20 mm')
        if clear.get('provenance') not in ('measured', 'assumed'):
            errors.append(f'{where}: keep_clear `provenance` is measured or assumed')
    return errors


def fitted_parts(profile):
    """
    The profile's fitted parts the lab can draw, for lab.json: metres and
    radians, outlines as [x, y]. Their `stops` are added by part_stops().
    """
    out = {}
    for name, part in ((profile or {}).get('fitted') or {}).items():
        if name not in FITTED or validate_fitted({'fitted': {name: part}}):
            continue
        if 'mesh' in part:
            camera = part.get('camera')
            out[name] = {
                'title': part['title'],
                'label': part.get('label') or name.capitalize(),
                'source': part.get('source', ''),
                'parent': part['parent'],
                'placement': part['placement'],
                'replaces': part['replaces'],
                'mesh': f'fitted_{name}',
                'file': part['mesh']['file'],
                'sha256': part['mesh']['sha256'],
                'scale': float(part['mesh']['scale']),
                'camera': ({'xyz': [round(v * part['mesh']['scale'], 6) for v in camera['at_mm']],
                            'look': [float(v) for v in camera['look']],
                            'up': [float(v) for v in camera['up']],
                            'hfov_deg': float(camera['hfov_deg']),
                            'width': camera['width'], 'height': camera['height']}
                           if camera else None),
                'keep_clear': ({'of': list(clear['of']),
                                'clearance': round(clear['clearance_mm'] / 1000, 6)}
                               if (clear := part.get('keep_clear')) else None),
                'stops': {},
            }
            continue
        measured = part.get('measured') or {}
        out[name] = {
            'label': part.get('label') or name.capitalize(),
            'title': part['title'],
            'source': part.get('source', ''),
            'parent': part['parent'],
            'xyz': [round(v / 1000, 6) for v in part['at_mm']],
            'yaw': round(math.radians(part['yaw_deg']), 6),
            'placement': part['placement'],
            'shapes': [{'name': s['name'],
                        'z': [round(v / 1000, 6) for v in s['z_mm']],
                        'outline': [[round(x / 1000, 6), round(y / 1000, 6)]
                                    for x, y in s['outline_mm']]}
                       for s in part['shapes']],
            'measured': ({'stops': {j: [float(a), float(b)] for j, (a, b) in measured['stops'].items()},
                          'date': str(measured.get('date', '')),
                          'record': str(measured.get('record', '')),
                          'within_deg': float(measured['within_deg'])}
                         if measured else None),
        }
    return out


def stl_surface(data, step=SURFACE_STEP, keep=None):
    """
    Points spread over every triangle of a binary STL, no farther apart
    than `step` along an edge. `keep(a, b, c)` may skip a triangle by its
    corners before it is sampled.
    """
    count = struct.unpack_from('<I', data, 80)[0]
    out = []
    for i in range(count):
        a0, a1, a2, b0, b1, b2, c0, c1, c2 = struct.unpack_from('<9f', data, 84 + 50 * i + 12)
        if keep and not keep((a0, a1, a2), (b0, b1, b2), (c0, c1, c2)):
            continue
        edge = max(math.dist((a0, a1, a2), (b0, b1, b2)), math.dist((b0, b1, b2), (c0, c1, c2)),
                   math.dist((c0, c1, c2), (a0, a1, a2)))
        n = max(1, math.ceil(edge / step))
        for u in range(n + 1):
            for v in range(n + 1 - u):
                s, t = u / n, v / n
                out.append((a0 + s * (b0 - a0) + t * (c0 - a0), a1 + s * (b1 - a1) + t * (c1 - a1),
                            a2 + s * (b2 - a2) + t * (c2 - a2)))
    return out


def _first_contact(points, centre, sign, shapes):
    """
    How far a joint turns each way before any of `points` meets a shape:
    (positive, negative), radians, None where it never does, 0 where one
    is inside a shape already. Everything is in the part's frame, whose z
    is the joint's axis through `centre`; `sign` is +1 if a positive turn
    is anticlockwise seen from above, -1 if clockwise.
    """
    two = 2 * math.pi
    cx, cy = centre
    up = down = math.inf
    for x, y, z in points:
        dx, dy = x - cx, y - cy
        r2 = dx * dx + dy * dy
        if r2 < 1e-12:
            continue
        phi = math.atan2(dy, dx)
        for outline, z0, z1 in shapes:
            if not z0 <= z <= z1:
                continue
            if _inside(outline, x, y):
                return 0.0, 0.0
            # Where the point's circle crosses each edge of the outline.
            for i, (x1, y1) in enumerate(outline):
                x2, y2 = outline[(i + 1) % len(outline)]
                ex, ey, fx, fy = x2 - x1, y2 - y1, x1 - cx, y1 - cy
                a = ex * ex + ey * ey
                b = 2 * (fx * ex + fy * ey)
                disc = b * b - 4 * a * (fx * fx + fy * fy - r2)
                if a == 0 or disc < 0:
                    continue
                root = math.sqrt(disc)
                for t in ((-b - root) / (2 * a), (-b + root) / (2 * a)):
                    if 0 <= t <= 1:
                        turn = (math.atan2(fy + t * ey, fx + t * ex) - phi) % two
                        ahead, behind = (turn, -turn % two) if sign > 0 else (-turn % two, turn)
                        up, down = min(up, ahead), min(down, behind)
    return (None if up == math.inf else up), (None if down == math.inf else down)


_STOPS = {}


def part_stops(root, profile, part):
    """
    {joint: [lower, upper]}: where the part stops each joint on its parent
    link that turns about the part's own vertical, each end the joint's own
    limit where the part never meets it. Raises ValueError if the part is
    already in the arm with every joint at zero.
    """
    key = (str(root), json.dumps(part, sort_keys=True))
    if key in _STOPS:
        return _STOPS[key]
    urdf = pathlib.Path(root) / VENDOR / profile['description']['urdf']
    links, joints = parse_urdf(urdf.read_text())
    x0, y0, z0 = part['xyz']
    cyaw, syaw = math.cos(part['yaw']), math.sin(part['yaw'])

    def to_part(p):
        dx, dy = p[0] - x0, p[1] - y0
        return (cyaw * dx + syaw * dy, -syaw * dx + cyaw * dy, p[2] - z0)

    shapes = [([tuple(p) for p in s['outline']], s['z'][0], s['z'][1]) for s in part['shapes']]
    low = min(z for _, z, _ in shapes)
    high = max(z for _, _, z in shapes)
    stops = {}
    for joint in joints:
        if joint['parent'] != part['parent'] or joint['type'] != 'revolute':
            continue
        origin = _rpy_matrix(joint['rpy'])
        axis = _turn(origin, joint['axis'])
        # The axis as the part sees it: only one along the part's own
        # vertical turns its link in the plane the outlines are drawn in.
        # Within a thousandth of a radian: upstream writes pi as 3.14159.
        ax, ay = cyaw * axis[0] + syaw * axis[1], -syaw * axis[0] + cyaw * axis[1]
        norm = math.sqrt(sum(v * v for v in axis)) or 1.0
        if math.hypot(ax, ay) > 1e-3 * norm:
            continue
        centre = to_part(joint['xyz'])[:2]
        reach = max(math.hypot(x - centre[0], y - centre[1])
                    for outline, _, _ in shapes for x, y in outline)
        points = {}
        for visual in links[joint['child']]['visuals']:
            place = _rpy_matrix(visual['rpy'])
            scale = visual['scale']

            def in_parent(p, place=place, scale=scale, visual=visual):
                q = _turn(place, (p[0] * scale[0], p[1] * scale[1], p[2] * scale[2]))
                q = _turn(origin, (q[0] + visual['xyz'][0], q[1] + visual['xyz'][1],
                                   q[2] + visual['xyz'][2]))
                return to_part((q[0] + joint['xyz'][0], q[1] + joint['xyz'][1],
                                q[2] + joint['xyz'][2]))

            def keep(*corners, in_parent=in_parent):
                zs = [in_parent(c)[2] for c in corners]
                return max(zs) >= low and min(zs) <= high

            source = mesh_path(urdf.parent, visual['file'])
            for p in stl_surface(source.read_bytes(), keep=keep):
                q = in_parent(p)
                if low <= q[2] <= high and math.hypot(q[0] - centre[0], q[1] - centre[1]) <= reach:
                    points.setdefault(tuple(round(v / SURFACE_GRID) for v in q), q)
        if not points:
            continue
        ahead, behind = _first_contact(points.values(), centre, 1 if axis[2] * norm > 0 else -1, shapes)
        if ahead == 0.0:
            raise ValueError(f'the {part["title"].lower()} is inside {joint["child"]} with every '
                             f'joint at zero: move it in the profile')
        lower, upper = joint.get('lower', -math.pi), joint.get('upper', math.pi)
        if ahead is None and behind is None:
            continue
        stops[joint['name']] = [round(max(lower, -behind), 4) if behind is not None else lower,
                                round(min(upper, ahead), 4) if ahead is not None else upper]
    _STOPS[key] = stops
    return stops


def check_fitted(root, profile):
    """
    Where each fitted part stops the arm, against where the real arm
    stopped: problems as strings. Needs the fetched description, so a
    checkout without it (CI's course job) checks only the block's form.
    """
    errors = validate_fitted(profile)
    urdf = pathlib.Path(root) / VENDOR / ((profile or {}).get('description') or {}).get('urdf', '')
    if errors or not urdf.is_file():
        return errors
    model_links = None
    for name, part in fitted_parts(profile).items():
        where = f'profile fitted part {name!r}'
        if 'mesh' in part:
            if model_links is None:
                model_links = parse_urdf(urdf.read_text())[0]
            visuals = (model_links.get(part['parent']) or {}).get('visuals', [])
            if not any(v['mesh'] == part['replaces'] for v in visuals):
                errors.append(f'{where}: {part["parent"]} has no mesh {part["replaces"]!r} to replace')
            for link in (part.get('keep_clear') or {}).get('of', []):
                if link not in model_links:
                    errors.append(f'{where}: keep_clear names {link!r}, which the description has no link of')
                elif link == part['parent']:
                    errors.append(f'{where}: keep_clear names {link!r}, the link the part is on')
            source = pathlib.Path(root) / part['file']
            if source.is_file():
                got = hashlib.sha256(source.read_bytes()).hexdigest()
                if got != part['sha256']:
                    errors.append(f'{where}: {part["file"]} does not match its sha256 in the '
                                  f'profile: `make so101-fetch` fetches it again')
            continue
        try:
            stops = part_stops(root, profile, part)
        except (ValueError, OSError, KeyError, struct.error) as error:
            errors.append(f'{where}: {error} (a mesh cut off part-way? `make so101-fetch` '
                          f'fetches the arm again)' if isinstance(error, struct.error) else f'{where}: {error}')
            continue
        measured = part['measured']
        if not measured:
            continue
        for joint, real in measured['stops'].items():
            lab = stops.get(joint)
            if lab is None:
                errors.append(f'{where}: the real {joint} stopped at {real}, but in the lab '
                              f'the part never meets it: move it in the profile')
                continue
            for end, here, there in (('lower', lab[0], real[0]), ('upper', lab[1], real[1])):
                if abs(math.degrees(here - there)) > measured['within_deg']:
                    errors.append(
                        f'{where}: {joint} stops at {math.degrees(here):+.1f} deg in the lab '
                        f'and at {math.degrees(there):+.1f} deg on the real arm ({end} end, '
                        f'measured {measured["date"]}), more than {measured["within_deg"]:g} deg '
                        f'apart. Move the part in the profile (at_mm, yaw_deg) until they agree, '
                        f'or measure the arm again')
    return errors


# ------------------------------------------------------------------ meshes

#: A compact mesh: indexed, positions quantised to 16 bits over the
#: mesh's own bounding box. Upstream's binary STLs repeat every vertex
#: about six times and spend 50 bytes a triangle; this is about 9.
#:
#:   b'3VNM'  u32 version  u32 vertices  u32 indices
#:   f32[3] minimum  f32[3] step          (position = minimum + q * step)
#:   u16[vertices * 3] q,  padded to 4 bytes
#:   u16 or u32 [indices]                 (u32 once vertices > 65535)
#:
#: 16 bits across a part 12 cm long is 2 micrometres: far below what a
#: printer, or a screen, can show.
MESH_MAGIC = b'3VNM'
MESH_VERSION = 1


def pack_stl(data):
    """Return (packed bytes, triangles) for a binary STL's bytes."""
    if data[:5].lower() == b'solid' and b'facet' in data[:512]:
        # ASCII (upstream's optional parts come so): its corners, in order.
        corners = [tuple(float(v) for v in line.split()[1:4])
                   for line in data.decode('ascii', 'replace').splitlines()
                   if line.strip().startswith('vertex')]
        if not corners or len(corners) % 3 or b'endsolid' not in data[-256:]:
            raise ValueError('an ASCII STL cut off part-way')
        return _pack_corners(corners), len(corners) // 3
    if len(data) < 84:
        raise ValueError('shorter than an STL header: the download was cut off')
    count = struct.unpack_from('<I', data, 80)[0]
    if count == 0 or len(data) < 84 + 50 * count:
        raise ValueError(f'says {count} triangles but holds {(len(data) - 84) // 50}: '
                         f'the download was cut off')
    body = memoryview(data)[84:84 + 50 * count]
    corners = []
    for record in struct.iter_unpack('<12fH', body):
        corners.append(record[3:6])
        corners.append(record[6:9])
        corners.append(record[9:12])
    return _pack_corners(corners), count


def _pack_corners(corners):
    """The packed mesh for triangle corners, three a triangle, in order."""
    low = [min(c[i] for c in corners) for i in range(3)]
    high = [max(c[i] for c in corners) for i in range(3)]
    step = [(high[i] - low[i]) / 65535 or 1e-9 for i in range(3)]
    index_of, quantised, indices = {}, [], []
    for x, y, z in corners:
        key = (round((x - low[0]) / step[0]), round((y - low[1]) / step[1]),
               round((z - low[2]) / step[2]))
        found = index_of.get(key)
        if found is None:
            found = index_of[key] = len(index_of)
            quantised.extend(key)
        indices.append(found)
    vertices = len(index_of)
    out = bytearray(MESH_MAGIC)
    out += struct.pack('<III', MESH_VERSION, vertices, len(indices))
    out += struct.pack('<6f', *low, *step)
    out += struct.pack(f'<{len(quantised)}H', *quantised)
    if len(out) % 4:
        out += b'\0' * (4 - len(out) % 4)
    wide = vertices > 65535
    out += struct.pack(f'<{len(indices)}{"I" if wide else "H"}', *indices)
    return bytes(out)


# ------------------------------------------------------------------ code

#: Which code carries each thing the lab does, as data: see the file.
TRACES = 'course/traces.yaml'
#: A snippet longer than this is cut, with the cut said, not hidden.
MAX_SNIPPET_LINES = 70


def shown(path, root):
    """A path for a message: relative to the repository when it is inside it."""
    try:
        return str(pathlib.Path(path).relative_to(root))
    except ValueError:
        return str(path)


def load_traces(root):
    """course/traces.yaml, or None if this checkout has none."""
    path = pathlib.Path(root) / TRACES
    if not path.exists():
        return None
    try:
        return yaml.safe_load(path.read_text()) or {}
    except yaml.YAMLError as error:
        return {'_error': f'{TRACES} does not parse: {error}'}


def _python_symbol(text, symbol):
    """(first, last) lines of a function or Class.method, decorators included."""
    tree = ast.parse(text)
    parts = symbol.split('.')
    nodes = tree.body
    found = None
    for depth, name in enumerate(parts):
        found = next((n for n in nodes if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef,
                                                        ast.ClassDef)) and n.name == name), None)
        if found is None:
            return None
        nodes = found.body
    first = min([found.lineno] + [d.lineno for d in found.decorator_list])
    return first, found.end_lineno


def _skip_literal(text, i):
    """If a C++ string, char literal or comment starts at i, the index just past it; else i."""
    if text.startswith('//', i):
        j = text.find('\n', i)
        return len(text) if j < 0 else j
    if text.startswith('/*', i):
        j = text.find('*/', i + 2)
        return len(text) if j < 0 else j + 2
    if text[i] in '"\'':
        quote, j = text[i], i + 1
        while j < len(text) and text[j] != quote:
            j += 2 if text[j] == '\\' else 1
        return j + 1
    return i


def _match(text, i, opening, closing):
    """The index just past the bracket that closes the one at i, literals skipped; -1 if none."""
    depth = 0
    while i < len(text):
        j = _skip_literal(text, i)
        if j != i:
            i = j
            continue
        if text[i] == opening:
            depth += 1
        elif text[i] == closing:
            depth -= 1
            if depth == 0:
                return i + 1
        i += 1
    return -1


_QUALIFIER = re.compile(r'\s*(?:const|noexcept|override|final|volatile|&&|&|->\s*[\w:<>,\s*&]+?(?=\s*[{:]))')
_MEMBER = re.compile(r'\s*[\w:]+(?:<[^;{}()]*>)?\s*')


def _body_open(text, i):
    """
    After a parameter list's `)` at i: the index of the body's `{` if this
    is a definition, else None (a call, a declaration, `= default`). Steps
    over qualifiers and a constructor's initialiser list, whose `a_{a}`
    braces are not the body.
    """
    while True:
        m = _QUALIFIER.match(text, i)
        if not m or m.end() == i:
            break
        i = m.end()
    while i < len(text) and text[i].isspace():
        i += 1
    if i < len(text) and text[i] == ':' and not text.startswith('::', i):
        i += 1
        while True:
            m = _MEMBER.match(text, i)
            if not m:
                return None
            i = m.end()
            if i >= len(text) or text[i] not in '({':
                return None
            i = _match(text, i, text[i], ')' if text[i] == '(' else '}')
            if i < 0:
                return None
            while i < len(text) and text[i].isspace():
                i += 1
            if i < len(text) and text[i] == ',':
                i += 1
                continue
            break
    return i if i < len(text) and text[i] == '{' else None


def _cpp_symbol(text, symbol):
    """
    (first, last) lines of a C++ function definition named `symbol`
    (`Class::method` or a free function), with the comment block above it.
    A declaration, a call (`if (f(a)) {`) and `= default` are skipped:
    after the parameter list must come only qualifiers, an initialiser
    list and the body.
    """
    lines = text.splitlines()
    pattern = re.compile(r'(?<![\w:.>])' + re.escape(symbol) + r'\s*\(')
    for match in pattern.finditer(text):
        # Not inside a comment or string: the line before the match has no
        # unclosed literal (good enough for definitions, which start lines).
        line_start = text.rfind('\n', 0, match.start()) + 1
        before = text[line_start:match.start()]
        if '//' in before or before.count('"') % 2 or re.search(r'\b(?:if|while|for|return|switch)\b|[=(,]', before):
            continue
        close = _match(text, match.end() - 1, '(', ')')
        if close < 0:
            continue
        open_at = _body_open(text, close)
        if open_at is None:
            continue
        stop = _match(text, open_at, '{', '}')
        if stop < 0:
            return None
        first = text.count('\n', 0, match.start())
        # The definition starts at its return type: back up over a line
        # that holds only the return type, never over a blank line, a
        # comment or the end of something else.
        if not before.strip() and first > 0:
            prev = lines[first - 1].strip()
            if prev and not prev.startswith(('//', '/*', '*')) and prev[-1] not in ';{}':
                first -= 1
        while first > 0 and lines[first - 1].strip().startswith(('//', '///', '*', '/*')):
            first -= 1
        return first + 1, text.count('\n', 0, stop - 1) + 1
    return None


def _yaml_symbol(text, symbol):
    """
    (first, last) lines of a YAML key path such as `a.b`, comments kept.
    The first key is matched at the top level only, each later key one
    level inside the one before: `arm_controller` is the top-level block,
    not a key of the same name nested in another.
    """
    lines = text.splitlines()

    def indent_of(n):
        return len(lines[n]) - len(lines[n].lstrip())

    def content(n):
        stripped = lines[n].lstrip()
        return bool(stripped) and not stripped.startswith('#')

    start, end, level = 0, len(lines), 0
    hit = None
    for key in symbol.split('.'):
        hit = None
        child = None
        for n in range(start, end):
            if not content(n):
                continue
            if child is None:
                child = indent_of(n)
                if child < level:
                    break
            if indent_of(n) < child:
                break
            if indent_of(n) == child and lines[n].lstrip().split(':', 1)[0] == key and ':' in lines[n]:
                hit = n
                break
        if hit is None:
            return None
        level = indent_of(hit)
        # The block: until the next content line at or above the key's level.
        end = len(lines)
        for n in range(hit + 1, len(lines)):
            if content(n) and indent_of(n) <= level:
                if indent_of(n) == level and lines[n].lstrip().startswith('- ') and n > hit:
                    continue
                end = n
                break
        start, level = hit + 1, level + 1
    last = hit
    for n in range(hit + 1, end):
        if content(n):
            last = n
    return hit + 1, last + 1


def extract(root, file, symbol):
    """
    A snippet of the repository, found by symbol: {file, symbol, start,
    end, lang, code, cut}. Raises ValueError, with a reason, if the file
    or the symbol is not there.
    """
    path = pathlib.Path(root) / file
    if not path.is_file():
        raise ValueError(f'{file} does not exist')
    text = path.read_text()
    lang = {'.py': 'python', '.cpp': 'cpp', '.hpp': 'cpp', '.h': 'cpp',
            '.yaml': 'yaml', '.yml': 'yaml'}.get(path.suffix)
    finder = {'python': _python_symbol, 'cpp': _cpp_symbol, 'yaml': _yaml_symbol}.get(lang)
    if finder is None:
        raise ValueError(f'{file}: no way to find symbols in {path.suffix} files')
    try:
        span = finder(text, symbol)
    except SyntaxError as error:
        raise ValueError(f'{file} does not parse: {error}') from None
    if span is None:
        raise ValueError(f'{file} has no `{symbol}`')
    first, last = span
    body = text.splitlines()[first - 1:last]
    cut = len(body) > MAX_SNIPPET_LINES
    return {'file': file, 'symbol': symbol, 'start': first, 'end': last, 'lang': lang,
            'code': '\n'.join(body[:MAX_SNIPPET_LINES]), 'cut': cut}


def stop_lines(snippet, at):
    """The snippet's line numbers that hold `at`: a stop needs exactly one."""
    return [snippet['start'] + i for i, line in enumerate(snippet['code'].split('\n')) if at in line]


def check_stops(where, stops, snippet):
    """
    Problems with a span's `stops:`, the lines the debugger halts on. They
    are found by their text, so code that moves keeps its stops and code
    that changes under one fails here.
    """
    if not isinstance(stops, list) or not stops:
        return [f'{where} has no `stops`, the lines the debugger halts on']
    errors = []
    for stop in stops:
        if not isinstance(stop, dict) or not isinstance(stop.get('at'), str) or not stop['at']:
            errors.append(f'{where}: each stop has `at`, a piece of one line')
            continue
        extra = set(stop) - {'at', 'vars', 'when'}
        if extra:
            errors.append(f'{where}: stop {stop["at"]!r} has unknown {", ".join(sorted(map(str, extra)))}')
        shown = stop.get('vars', {})
        if not isinstance(shown, dict) or not all(
                isinstance(k, str) and isinstance(v, str) for k, v in shown.items()):
            errors.append(f'{where}: stop {stop["at"]!r}: `vars` maps a name to text')
        found = stop_lines(snippet, stop['at'])
        if len(found) != 1:
            errors.append(f'{where}: stop {stop["at"]!r} is on {len(found)} lines of '
                          f'`{snippet["symbol"]}`, and must be on exactly one')
    return errors


def validate_traces(root, traces, facts):
    """Every problem with course/traces.yaml: shape, and every symbol found."""
    if traces is None:
        return []
    where = TRACES
    if not isinstance(traces, dict):
        return [f'{where} is a mapping: repository, traces, tests']
    if '_error' in traces:
        return [traces['_error']]
    errors = []
    for part in ('traces', 'tests'):
        if not isinstance(traces.get(part) or {}, dict):
            errors.append(f'{where}: `{part}` is a mapping of ids')
    if errors:
        return errors

    def place(label, file):
        # The site image copies src/ and nothing else of the code: a
        # snippet from anywhere else would pass here and fail there.
        if isinstance(file, str) and (not file.startswith('src/') or '..' in pathlib.PurePosixPath(file).parts):
            errors.append(f'{label}: `file` must be under src/ (what the site image copies), not {file!r}')
            return False
        return True

    for tid, trace in (traces.get('traces') or {}).items():
        if not isinstance(trace, dict) or not trace.get('title') or not isinstance(trace.get('spans'), list) \
                or not trace['spans']:
            errors.append(f'{where}: trace {tid!r} needs a `title` and a list of `spans`')
            continue
        for i, span in enumerate(trace['spans'], 1):
            if not isinstance(span, dict):
                errors.append(f'{where}: trace {tid} span {i} is not a mapping')
                continue
            for key in ('layer', 'file', 'symbol', 'note'):
                if not isinstance(span.get(key), str) or not span.get(key):
                    errors.append(f'{where}: trace {tid} span {i} has no `{key}`')
            if isinstance(span.get('file'), str) and isinstance(span.get('symbol'), str) \
                    and place(f'{where}: trace {tid} span {i}', span['file']):
                try:
                    found = extract(root, span['file'], span['symbol'])
                except ValueError as error:
                    errors.append(f'{where}: trace {tid} span {i}: {error}')
                else:
                    errors.extend(check_stops(f'{where}: trace {tid} span {i}',
                                              span.get('stops'), found))
    for tid, test in (traces.get('tests') or {}).items():
        twhere = f'{where}: test {tid!r}'
        if not isinstance(test, dict):
            errors.append(f'{twhere} is not a mapping')
            continue
        for key in ('title', 'file', 'symbol', 'note'):
            if not isinstance(test.get(key), str) or not test.get(key):
                errors.append(f'{twhere} has no `{key}`')
        if isinstance(test.get('file'), str) and isinstance(test.get('symbol'), str) \
                and place(twhere, test['file']):
            try:
                extract(root, test['file'], test['symbol'])
            except ValueError as error:
                errors.append(f'{twhere}: {error}')
        if not isinstance(test.get('check'), dict):
            errors.append(f'{twhere} needs a `check`, the state it asserts, in the lab\'s check syntax')
        else:
            errors.extend(validate_lab(twhere, {'brief': '-', 'tasks': [{'do': '-', 'check': test['check']}]},
                                       facts))
    return errors


def validate_code_refs(where, lab, traces, scene):
    """A lesson's `lab: code:` names traces and tests that exist, and a
    test's live check needs only what the lesson's scene has."""
    code = lab.get('code') if isinstance(lab, dict) else None
    if code is None:
        return []
    if not isinstance(code, list):
        return [f'{where}: lab `code` is a list of trace and test ids']
    traces = traces if isinstance(traces, dict) else {}
    known_t = traces.get('traces') if isinstance(traces.get('traces'), dict) else {}
    known_s = traces.get('tests') if isinstance(traces.get('tests'), dict) else {}
    errors = []
    for cid in code:
        if not isinstance(cid, str):
            errors.append(f'{where}: lab `code` lists ids, not {cid!r}')
            continue
        if cid in known_t:
            continue
        if cid in known_s:
            check = known_s[cid].get('check') if isinstance(known_s[cid], dict) else None
            if isinstance(check, dict) and scene is not None:
                have = set(scene) | set(lab.get('scene') or [])
                for options in task_needs(check):
                    if not set(options) & have:
                        errors.append(f'{where}: test {cid!r} needs {" or ".join(options)}, '
                                      f'which this lesson\'s simulation does not have')
            continue
        errors.append(f'{where}: lab code {cid!r} is not a trace or a test in {TRACES} '
                      f'(traces: {", ".join(known_t)}; tests: {", ".join(known_s)})')
    return errors


def code_json(root, traces):
    """The traces and tests, snippets extracted, for lab.json."""
    if not traces:
        return None
    root = pathlib.Path(root)
    commit = os.environ.get('THREEVN_GIT_COMMIT', '')
    if not commit or commit == 'unknown':
        try:
            commit = subprocess.run(['git', 'rev-parse', 'HEAD'], cwd=root, capture_output=True,
                                    text=True, timeout=10).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            commit = ''
    # No commit known, no links: line numbers against a moving `main`
    # would point at the wrong lines.
    out = {'repository': traces.get('repository', ''), 'commit': commit,
           'traces': {}, 'tests': {}}
    for tid, trace in (traces.get('traces') or {}).items():
        spans = []
        for span in trace['spans']:
            found = extract(root, span['file'], span['symbol'])
            stops = [{'line': stop_lines(found, stop['at'])[0], 'vars': stop.get('vars', {}),
                      'when': stop.get('when', '')} for stop in span['stops']]
            spans.append(dict(found, layer=span['layer'], note=span['note'], stops=stops))
        out['traces'][tid] = {'title': trace['title'], 'spans': spans}
    for tid, test in (traces.get('tests') or {}).items():
        out['tests'][tid] = dict(extract(root, test['file'], test['symbol']), title=test['title'],
                                 note=test['note'], check=test['check'])
    return out


# ------------------------------------------------------------------ tasks

def lab_facts(root):
    """
    What a check may name: the robot's joints, poses and jog steps, and,
    when the fetched description is here, each joint's limits.

    Without vendor/ (CI's course job) the limits are unknown and an
    unreachable `above` or `below` is caught by the next full build.
    """
    profile = load_profile(root)
    if profile is None:
        return None
    teleop = pathlib.Path(root) / TELEOP
    joints = list(profile['arm']['joints']) + [profile['gripper']['joint']]
    limits = {}
    urdf = pathlib.Path(root) / VENDOR / profile['description']['urdf']
    if urdf.exists():
        for joint in arm_ranges(profile, parse_urdf(urdf.read_text())[1]):
            if joint['name'] in joints and 'lower' in joint and 'upper' in joint:
                limits[joint['name']] = (joint['lower'], joint['upper'])
    return {'joints': joints, 'poses': list(profile['poses']), 'limits': limits,
            'steps': len(jog_steps(root)) if teleop.exists() else None,
            'fitted': list(profile.get('fitted') or {})}


def _number(value):
    """A real, finite number: YAML's true is an int to Python, and .nan a float."""
    return (isinstance(value, numbers.Real) and not isinstance(value, bool)
            and math.isfinite(value))


def validate_lab(where, lab, facts, scene=None):
    """
    Every problem with one lesson's `lab:` block, as strings. `scene` is
    the features the lesson's simulation has, when known: a task may not
    ask for one it lacks.
    """
    errors = []
    steps = (facts or {}).get('steps')
    if not isinstance(lab, dict):
        return [f'{where}: `lab` must be a mapping with `brief` and `tasks`']
    if not lab.get('brief') or not isinstance(lab.get('brief'), str):
        errors.append(f'{where}: `lab` has no `brief`')
    own = lab.get('scene')
    if own is not None:
        if not isinstance(own, list):
            errors.append(f'{where}: lab `scene` is a list of features the lesson adds')
        else:
            for name in own:
                if name not in FEATURES:
                    errors.append(f'{where}: lab scene feature {name!r} is not one the '
                                  f'lab has (it has: {", ".join(FEATURES)})')
            if scene is not None:
                scene = list(scene) + [n for n in own if n in FEATURES]
    fits = lab.get('fits')
    if fits is not None:
        if not isinstance(fits, list) or not fits:
            errors.append(f'{where}: lab `fits` is a list of the parts this lesson fits '
                          f'to the arm')
        else:
            for name in fits:
                if name not in FITTED:
                    errors.append(f'{where}: lab fits {name!r}, which is not a part the '
                                  f'lab draws (it draws: {", ".join(FITTED)})')
                elif facts and name not in facts.get('fitted', ()):
                    errors.append(f'{where}: lab fits {name!r}, but the profile has no '
                                  f'`fitted: {name}:` block to draw it from')
            if scene is not None:
                scene = list(scene) + [n for n in fits if n in FITTED]
    tasks = lab.get('tasks')
    if not isinstance(tasks, list) or not tasks:
        return errors + [f'{where}: `lab` has no `tasks`']
    for i, task in enumerate(tasks, 1):
        twhere = f'{where} lab task {i}'
        if not isinstance(task, dict) or not task.get('do') or not isinstance(task['do'], str):
            errors.append(f'{twhere}: has no `do`')
            continue
        if 'hint' in task and not isinstance(task['hint'], str):
            errors.append(f'{twhere}: `hint` is a sentence')
        check = task.get('check')
        if not isinstance(check, dict) or not check:
            errors.append(f'{twhere}: has no `check`, so the lab cannot tell when it is done')
            continue
        for key in check:
            if key not in CHECK_KEYS:
                errors.append(f'{twhere}: check `{key}` is not one the lab knows '
                              f'(known: {", ".join(CHECK_KEYS)})')
        joint = check.get('joint')
        bounds = [k for k in ('at', 'above', 'below') if k in check]
        if joint is not None and not isinstance(joint, str):
            errors.append(f'{twhere}: `joint` is a joint\'s name')
            joint = None
        if joint is not None:
            if facts and joint not in facts['joints']:
                errors.append(f'{twhere}: joint {joint!r} is not one the robot has '
                              f'(it has: {", ".join(facts["joints"])})')
            if not bounds:
                errors.append(f'{twhere}: joint {joint!r} needs one of `at`, `above`, `below`')
        elif bounds:
            errors.append(f'{twhere}: `{bounds[0]}` needs a `joint`')
        if 'at' in check and check['at'] not in ('upper', 'lower'):
            errors.append(f'{twhere}: `at` is {check["at"]!r}; it is `upper` or `lower`')
        for key in ('above', 'below'):
            if key in check and not _number(check[key]):
                errors.append(f'{twhere}: `{key}` is radians, a number')
        # A bound the joint cannot pass is a task nobody can finish.
        span = (facts or {}).get('limits', {}).get(joint)
        if span:
            lower, upper = span
            if _number(check.get('above')) and check['above'] >= upper:
                errors.append(f'{twhere}: {joint} can never be above {check["above"]}: '
                              f'its upper limit is {upper:g}')
            if _number(check.get('below')) and check['below'] <= lower:
                errors.append(f'{twhere}: {joint} can never be below {check["below"]}: '
                              f'its lower limit is {lower:g}')
        pose = check.get('pose')
        if pose is not None and not isinstance(pose, str):
            errors.append(f'{twhere}: `pose` is a pose\'s name')
        elif pose is not None and facts and pose not in facts['poses']:
            errors.append(f'{twhere}: pose {pose!r} is not in the profile '
                          f'(it has: {", ".join(facts["poses"])})')
        tool = check.get('tool')
        if tool is not None:
            if not isinstance(tool, dict) or not tool:
                errors.append(f'{twhere}: `tool` is a mapping such as {{z_below: 0.05}}')
            else:
                for key, value in tool.items():
                    if key not in TOOL_KEYS:
                        errors.append(f'{twhere}: tool `{key}` is not one of '
                                      f'{", ".join(TOOL_KEYS)}')
                    elif not _number(value):
                        errors.append(f'{twhere}: tool `{key}` is metres, a number')
        if 'contact' in check and check['contact'] is not True:
            errors.append(f'{twhere}: `contact` can only be `true`')
        if 'step' in check:
            step = check['step']
            if not isinstance(step, int) or isinstance(step, bool) or step < 1:
                errors.append(f'{twhere}: `step` is a jog step size, counted from 1')
            elif steps and check['step'] > steps:
                errors.append(f'{twhere}: `step` is 1 to {steps}, the teleop\'s jog steps')
        if 'view' in check and (not isinstance(check['view'], str) or check['view'] not in VIEWS):
            errors.append(f'{twhere}: view {check["view"]!r} is one of {", ".join(VIEWS)}')
        if 'did' in check and (not isinstance(check['did'], str) or check['did'] not in EVENTS):
            errors.append(f'{twhere}: did {check["did"]!r} is one of {", ".join(EVENTS)}')
        if 'taken_off' in check and (not isinstance(check['taken_off'], str) or check['taken_off'] not in FITTED):
            errors.append(f'{twhere}: taken_off {check["taken_off"]!r} is a fitted part, one of {", ".join(FITTED)}')
        if scene is not None:
            for options in task_needs(check):
                if not set(options) & set(scene):
                    errors.append(f'{twhere}: needs {" or ".join(options)}, which this '
                                  f'lesson\'s simulation does not have yet (add it to the '
                                  f'stage\'s `scene: adds:` or the lesson\'s `lab: scene:`)')
    return errors


def lab_lessons(view):
    """The lessons that carry a lab block, in course order."""
    return [le for st in view for le in st['lessons'] if le.get('lab')]


def tasks_json(view, render_inline, render_block):
    """Every lesson's lab tasks, keyed by lesson id, for the page."""
    out = {}
    have = scenes(view)
    for lesson in lab_lessons(view):
        out[lesson['id']] = {
            'title': lesson['title'],
            'stage': lesson['stage']['title'],
            'href': f'lesson-{lesson["id"]}.html',
            # The parts fitted to the arm by this lesson: on the Lab page
            # its tasks run with these on and the others off.
            'fitted': [n for n in FITTED if n in have.get(lesson['id'], ([], ''))[0]],
            'brief': render_block(lesson['lab']['brief']),
            'tasks': [{'do': render_inline(t['do']), 'check': t['check'],
                       'hint': render_inline(t['hint']) if t.get('hint') else ''}
                      for t in lesson['lab']['tasks']],
        }
    return out


# ------------------------------------------------------------------ pages

#: The lab page's own styles. Inline, like the rest: the CSP allows
#: inline styles and not inline scripts.
LAB_STYLE = """
body.lab { display: flex; flex-direction: column; height: 100vh; height: 100dvh;
           overflow: hidden; }
body.lab header.site { margin-bottom: 0; flex: none; }
/* width and margin: in a flex column, `margin: 0 auto` shrinks a box to
   its content, and everything in the lab is positioned, so it would be 0. */
body.lab > .wrap { flex: 1; min-height: 0; max-width: none; width: 100%; margin: 0;
                   padding: 0; display: flex; flex-direction: column; }
body.lab > .wrap > main { flex: 1; min-height: 0; display: flex; }
body.lab footer.site { display: none; }
.lab { position: relative; flex: 1; min-height: 0; overflow: hidden;
       background:
         radial-gradient(ellipse at 50% 30%, color-mix(in srgb, var(--accent) 10%, transparent), transparent 65%),
         var(--bg); }
.lab-view { position: absolute; inset: 0; touch-action: none; }
.lab-view canvas { display: block; width: 100%; height: 100%; outline: none; }
.lab-view canvas:focus-visible { box-shadow: inset 0 0 0 2px var(--accent); }
.lab-msg { position: absolute; left: 50%; top: 42%; transform: translate(-50%, -50%);
           width: min(520px, calc(100% - 40px)); text-align: center; color: var(--dim);
           font-size: 15px; z-index: 1; }
.lab-msg .bar { height: 4px; border-radius: 4px; background: var(--sunken); overflow: hidden;
                margin: 12px auto 0; max-width: 260px; }
.lab-msg .bar span { display: block; height: 100%; width: 0; background: var(--thread);
                     transition: width .2s; }
.lab[data-state="ready"] .lab-msg { display: none; }
.lab[data-state="error"] .lab-msg { color: var(--bad); }

/* Panels float over the view: glass in either theme. */
.lab-col { position: absolute; top: 14px; bottom: 64px; display: flex; flex-direction: column;
           gap: 12px; z-index: 2; pointer-events: none; width: 340px; }
.lab-col.left { left: 14px; }
.lab-col.right { right: 14px; }
.panel { pointer-events: auto; background: color-mix(in srgb, var(--panel) 84%, transparent);
         backdrop-filter: blur(14px) saturate(1.2); -webkit-backdrop-filter: blur(14px) saturate(1.2);
         border: 1px solid color-mix(in srgb, var(--line) 85%, transparent); border-radius: 14px;
         box-shadow: 0 10px 34px rgba(0, 0, 0, .16); overflow: hidden; display: flex;
         flex-direction: column; min-height: 0; }
.panel[hidden] { display: none; }
/* Grips: a column's inner edge sets its width, a panel's bottom edge its
   height, its corner both (lab.js). A panel pulled out by its title bar
   floats: anywhere over the view, sized by its right and bottom edges
   and its corner. Invisible until the pointer or the keyboard finds them. */
.panel { position: relative; }
.col-grip { position: absolute; top: 0; bottom: 0; width: 10px; cursor: ew-resize; pointer-events: auto;
            z-index: 1; touch-action: none; }
.col-grip.left { right: -11px; }
.col-grip.right { left: -11px; }
.panel-grip { position: absolute; z-index: 2; touch-action: none; }
.panel-grip.s { left: 14px; right: 14px; bottom: 0; height: 8px; cursor: ns-resize; }
.panel-grip.e { top: 14px; bottom: 14px; right: 0; width: 8px; cursor: ew-resize; }
.panel-grip.se { right: 0; bottom: 0; width: 16px; height: 16px; cursor: nwse-resize; }
.panel-grip.sw { left: 0; bottom: 0; width: 16px; height: 16px; cursor: nesw-resize; }
.lab-col .panel-grip.e { display: none; }
.lab-col.left .panel-grip.sw, .lab-col.right .panel-grip.se, .lab-float .panel-grip.sw { display: none; }
.col-grip::after, .panel-grip::after { content: ''; position: absolute; border-radius: 2px;
            background: var(--accent); opacity: 0; transition: opacity .12s; }
.col-grip::after { top: 30%; bottom: 30%; left: 4px; width: 3px; }
.panel-grip.s::after { left: 40%; right: 40%; bottom: 2px; height: 3px; }
.panel-grip.e::after { top: 40%; bottom: 40%; right: 2px; width: 3px; }
.panel-grip.se::after, .panel-grip.sw::after { width: 8px; height: 8px; bottom: 3px; background: none;
            border: solid var(--accent); border-width: 0 2px 2px 0; border-radius: 0 0 4px 0; }
.panel-grip.se::after { right: 3px; }
.panel-grip.sw::after { left: 3px; border-width: 0 0 2px 2px; border-radius: 0 0 0 4px; }
.col-grip:hover::after, .panel-grip:hover::after, .col-grip:focus-visible::after,
.panel-grip:focus-visible::after, .col-grip.dragging::after, .panel-grip.dragging::after { opacity: .7; }
.panel:hover > .panel-grip.se::after, .panel:hover > .panel-grip.sw::after { opacity: .35; }
.col-grip:focus-visible, .panel-grip:focus-visible { outline: none; }
body.resizing-x, body.resizing-x * { cursor: ew-resize !important; user-select: none; }
body.resizing-y, body.resizing-y * { cursor: ns-resize !important; user-select: none; }
body.resizing-se, body.resizing-se * { cursor: nwse-resize !important; user-select: none; }
body.resizing-sw, body.resizing-sw * { cursor: nesw-resize !important; user-select: none; }
body.moving, body.moving * { cursor: grabbing !important; user-select: none; }
/* Floating panels: their own layer over the view, under the tool bar. */
.lab-float { position: absolute; inset: 0; z-index: 2; pointer-events: none; }
.lab-float .panel { position: absolute; box-shadow: 0 14px 44px rgba(0, 0, 0, .24); }
#lab:not(.inline) .panel > header { cursor: grab; touch-action: none; }
#lab:not(.inline) .panel > header:focus-visible { outline: 2px solid var(--accent); outline-offset: -2px; }
.panel > header .dock { display: none; border: 0; background: none; color: var(--dim); cursor: pointer;
                        padding: 2px 6px; border-radius: 6px; }
.panel > header .dock svg { width: 14px; height: 14px; display: block; fill: none; stroke: currentColor;
                            stroke-width: 1.8; stroke-linecap: round; stroke-linejoin: round; }
.panel > header .dock:hover { background: var(--sunken); color: var(--ink); }
.lab-float .panel > header .dock { display: block; }
.panel > header { display: flex; align-items: center; gap: 8px; padding: 10px 12px 10px 14px;
                  border-bottom: 1px solid var(--line); flex: none; }
.panel > header h2 { margin: 0; font: 600 11px/1.4 var(--mono); text-transform: uppercase;
                     letter-spacing: .12em; color: var(--dim); flex: 1; }
.panel > header .x { border: 0; background: none; color: var(--dim); cursor: pointer;
                     font: 18px/1 var(--sans); padding: 2px 6px; border-radius: 6px; }
.panel > header .x:hover { background: var(--sunken); color: var(--ink); }
.panel .body { padding: 10px 14px 12px; overflow-y: auto; scrollbar-width: thin; font-size: 13.5px;
               line-height: 1.5; }
.panel p { margin: 0 0 8px; }
.panel code { font-size: .86em; }

/* joints: a name and angle, then [-] slider [+], then the range. The
   buttons are the teleop for a reader with no keyboard: the same steps,
   limits and messages as , and . (and [ and ] for the jaw). */
.jogbar { display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between;
          gap: 6px 12px; margin: 0 0 6px; font: 11px/1 var(--mono); color: var(--dim); }
.jogbar .grp { display: inline-flex; align-items: center; gap: 4px; }
.jogbar output { min-width: 82px; text-align: center; color: var(--ink); }
.jrow { padding: 6px 0 5px; border-top: 1px solid color-mix(in srgb, var(--line) 60%, transparent); }
.jhead { display: flex; align-items: center; gap: 6px; }
.jname { flex: 1; min-width: 0; display: inline-flex; align-items: center; text-align: left;
         border: 0; background: none; padding: 0; color: var(--ink); cursor: pointer;
         font: 12px/1.3 var(--mono); white-space: nowrap; }
span.jname { cursor: default; }
.jrow.sel .jname { color: var(--violet); }
.jrow.sel .jname::after { content: " \\25C2" / ""; }  /* seen, not read: aria-pressed says it */
.jrow .key { display: inline-grid; place-items: center; min-width: 17px; height: 17px;
             border: 1px solid var(--line); border-bottom-width: 2px; border-radius: 4px;
             font: 600 10px/1 var(--mono); color: var(--dim); margin-right: 6px;
             background: var(--panel); }
.jrow .deg { font: 12px/1 var(--mono); text-align: right; white-space: nowrap; }
.jrow .deg.lim { color: var(--warn); }
.jctl { display: flex; align-items: center; gap: 6px; margin-top: 5px; }
.jctl input[type=range] { flex: 1; min-width: 0; accent-color: var(--accent); margin: 0; }
.jrow .rng { font: 10.5px/1 var(--mono); color: var(--dim); white-space: nowrap;
             margin: 4px 0 0 36px; }
/* A fitted part's stops (the table clamp's, on the base), under the
   joint's own range; struck through while the part is taken off. */
.jrow .rng.fit { color: var(--warn); margin-top: 3px; }
.jrow .rng.fit.off { color: var(--dim); text-decoration: line-through; }
.jrow .rng.mine { color: var(--violet); margin-top: 3px; }
.jrow .mylim { display: flex; flex-wrap: wrap; align-items: center; gap: 4px 6px; margin-top: 6px;
  font: 11px/1 var(--mono); color: var(--dim); }
.jrow .mylim[hidden], .jrow .rng.mine[hidden] { display: none; }
.jrow .mylim input { width: 52px; padding: 3px 4px; font: inherit; color: var(--ink);
  background: transparent; border: 1px solid var(--line); border-radius: 5px; }
.jrow .mylim .chip { padding: 2px 8px; font-size: 11px; }
.jog, .tiny { flex: none; display: inline-grid; place-items: center; width: 30px; height: 26px;
              padding: 0; border: 1px solid var(--line); border-radius: 8px; background: var(--panel);
              color: var(--ink); font: 600 15px/1 var(--mono); cursor: pointer;
              touch-action: manipulation; user-select: none; -webkit-user-select: none;
              -webkit-touch-callout: none; }
.tiny { width: 28px; height: 24px; font-size: 13px; }
/* Hover only where there is a pointer to hover: on touch it sticks to the last tap. */
@media (hover: hover) {
  .jog:hover:not(:disabled), .tiny:hover:not(:disabled) { border-color: var(--accent); color: var(--accent); }
}
.jog:active:not(:disabled), .tiny:active:not(:disabled) { background: var(--sunken); }
.jog:disabled, .tiny:disabled { opacity: .45; cursor: default; }
/* A finger is bigger than a pointer, and has no keyboard to read keys from. */
@media (pointer: coarse) {
  .jog { width: 42px; height: 34px; font-size: 18px; }
  .tiny { width: 38px; height: 32px; }
  .jrow .rng { margin-left: 48px; }
}
/* The key legend is for a keyboard: hidden on a touch-only device. */
@media (pointer: coarse) and (not (any-pointer: fine)) { .keys { display: none; } }
.poses { display: flex; flex-wrap: wrap; gap: 6px; margin-top: 10px; }
.chip { border: 1px solid var(--line); background: var(--panel); color: var(--ink);
        border-radius: 999px; padding: 3px 11px; font: 550 12.5px/1.6 var(--sans); cursor: pointer; }
.chip:hover:not(:disabled) { border-color: var(--accent); color: var(--accent); }
.chip[aria-pressed="true"] { background: var(--accent); border-color: var(--accent); color: var(--bg); }
/* One look for anything that cannot be pressed yet, everywhere in the lab:
   greyed, no hover, and a title saying why. A greyed control with no
   reason reads as broken. */
#lab .chip:disabled, #lab select:disabled, #lab input:disabled {
  opacity: .45; cursor: not-allowed; }
.chip:disabled { border-style: dashed; }
/* The real arm (Lab page): its gate, its table, and the banner while it follows. */
.arm-state { margin: 0 0 8px; font-weight: 600; }
.arm-step { margin: 14px 0 4px; font-weight: 700; font-size: 12px; letter-spacing: .06em; text-transform: uppercase; }
.arm-buttons { display: flex; flex-wrap: wrap; gap: 6px; margin: 8px 0; align-items: center; }
.arm-buttons input { width: 7em; padding: 5px 8px; border: 1px solid var(--line); border-radius: 8px;
                     background: var(--panel); color: var(--ink); font: inherit; letter-spacing: .08em; }
.arm-buttons input.arm-name { width: 16em; max-width: 100%; letter-spacing: normal; }
.arm-buttons label { display: inline-flex; align-items: center; gap: 6px; min-width: 0; max-width: 100%; }
.arm-buttons label select { min-width: 0; max-width: 100%; flex: 1 1 auto; }
/* The Arm switch: a track and a knob. On, it is the warning colour, as
   the banner is while the real arm follows. */
.arm-switch { display: inline-flex; align-items: center; gap: 8px; padding: 3px 12px 3px 4px;
  border: 1px solid var(--line); border-radius: 999px; background: var(--panel); color: var(--ink);
  font: 650 12.5px/1.6 var(--sans); cursor: pointer; }
.arm-switch .knob { width: 34px; height: 18px; border-radius: 999px; background: var(--sunken);
  border: 1px solid var(--line); position: relative; transition: background .15s; }
.arm-switch .knob::after { content: ''; position: absolute; top: 1px; left: 1px; width: 14px; height: 14px;
  border-radius: 50%; background: var(--dim); transition: left .15s, background .15s; }
.arm-switch[aria-checked="true"] { border-color: var(--warn); }
.arm-switch[aria-checked="true"] .knob { background: var(--warn); border-color: var(--warn); }
.arm-switch[aria-checked="true"] .knob::after { left: 17px; background: var(--bg); }
.arm-switch:hover:not(:disabled) { border-color: var(--accent); }
.arm-switch:disabled { opacity: .45; cursor: not-allowed; }
.arm-scroll { overflow-x: auto; }
.webcam { display: block; width: 100%; aspect-ratio: 4 / 3; object-fit: contain; background: #000;
  border-radius: 8px; margin: 8px 0 4px; }
#cam-pick { max-width: 100%; min-width: 0; flex: 1 1 140px; }
.rec-fields label { display: inline-flex; gap: 6px; align-items: center; margin: 0; }
.rec-fields input { width: 15em; max-width: 100%; }
.rec-fields select { max-width: 14em; }
.rec-views { display: flex; gap: 8px; flex-wrap: wrap; }
.rec-views video { width: 160px; aspect-ratio: 4 / 3; object-fit: fill; border-radius: 8px; background: #000; }
.rec-views video[hidden] { display: none; }
.rec-views figure { margin: 0; }
.rec-views figure[hidden] { display: none; }
.rec-views figure img { display: block; width: 160px; aspect-ratio: 4 / 3; object-fit: fill; border-radius: 8px; background: #000; }
.rec-views figcaption { font-size: 11px; color: var(--dim); text-align: center; }
/* The Dataset panel's episodes: one row each, newest first; the open one marked. */
.ds-list { display: flex; flex-direction: column; gap: 4px; max-height: 14em; overflow-y: auto; margin: 6px 0; }
.ds-ep { text-align: left; border: 1px solid var(--line); background: var(--panel); color: var(--ink);
  border-radius: 8px; padding: 4px 8px; font: 12px/1.5 var(--sans); cursor: pointer; }
.ds-ep span { color: var(--dim); }
.ds-ep:hover:not(:disabled), .ds-ep[aria-current="true"] { border-color: var(--accent); }
.ds-ep:disabled { opacity: .45; cursor: not-allowed; }
.ds-view input[type="range"], #p-board input[type="range"] { width: 100%; margin: 6px 0; }
/* The planned move on the real board: its buttons, and the step it is at beside them where there is room. */
#p-board .poses { align-items: center; }
#p-board .poses .poses { margin: 0; }
#p-board .poses [hidden] { display: none; }
#p-board [data-plan-leg] { flex: 1 1 200px; }
#p-board .labnote { margin: 8px 0 0; }
/* The go of the lab's own arm, and the speed it has: still readable under the pointer. */
#p-board .chip.go:not(:disabled), #p-board .chip[aria-pressed="true"] {
  background: var(--accent); border-color: var(--accent); color: var(--bg); }
.ds-row { font-size: 11.5px; margin: 6px 0 0; white-space: pre; overflow-x: auto; }
.pad-live { display: grid; grid-template-columns: 72px 72px 1fr; gap: 10px; align-items: center; margin: 6px 0; }
.pad-live[hidden] { display: none; }
.pad-stick { position: relative; width: 72px; height: 72px; border-radius: 50%; border: 1px solid var(--line, #888); }
.pad-stick i { position: absolute; width: 12px; height: 12px; margin: -6px 0 0 -6px; border-radius: 50%;
  background: var(--accent, #f5b400); left: 50%; top: 50%; }
.pad-trig { display: grid; grid-template-columns: auto 1fr; gap: 4px 6px; align-items: center; font-size: 12px; }
.pad-trig b { display: block; height: 8px; border-radius: 4px; border: 1px solid var(--line, #888); overflow: hidden; }
.pad-trig b i { display: block; height: 100%; width: 0; background: var(--accent, #f5b400); }
.pad-live .sub { grid-column: 1 / -1; margin: 0; }
.pad-map { width: 100%; font-size: 12px; border-collapse: collapse; }
.pad-map th, .pad-map td { text-align: left; padding: 3px 6px 3px 0; vertical-align: top; }
.pad-map tbody th { white-space: nowrap; }
.arm-table { width: 100%; border-collapse: collapse; font-variant-numeric: tabular-nums; font-size: 12px; white-space: nowrap; }
.arm-table th, .arm-table td { text-align: left; padding: 3px 3px; border-top: 1px solid color-mix(in srgb, var(--line) 60%, transparent); }
.arm-table td.warn { color: var(--warn); font-weight: 700; }
.arm-health { margin: 4px 0; font-variant-numeric: tabular-nums; }
.arm-table th { font-weight: 600; color: color-mix(in srgb, var(--ink) 65%, transparent); }
.arm-live { position: absolute; top: 12px; left: 50%; transform: translateX(-50%); z-index: 5;
            padding: 6px 14px; border-radius: 999px; background: var(--warn); color: var(--bg);
            font-weight: 700; font-size: 13px; letter-spacing: .04em; pointer-events: none; }
.arm-live[hidden] { display: none; }
.panel .sub { color: var(--dim); font: 11px/1.5 var(--mono); margin: 8px 0 0; }

/* inspector */
.itabs { display: flex; gap: 2px; padding: 8px 10px 0; flex: none; flex-wrap: wrap; }
.itabs button { border: 0; background: none; color: var(--dim); font: 550 12px/1 var(--mono);
                padding: 6px 9px; border-radius: 7px 7px 0 0; cursor: pointer; }
.itabs button[aria-pressed="true"] { color: var(--ink); background: var(--sunken); }
.ipane { margin: 0; background: var(--term); color: var(--term-ink); font: 11.5px/1.55 var(--mono);
         padding: 10px 12px; border-radius: 0 8px 8px 8px; white-space: pre; overflow-x: auto;
         border-left: 0; min-height: 120px; }
.ipane .k { color: #8ab4ff; } .ipane .n { color: #6fdcae; } .ipane .c { color: #7f8aa3; }
.ipane .b0 { color: #7f8aa3; } .ipane .b1 { color: #b9a2ff; } .ipane .b2 { color: #4fd1c1; }
.ipane .b3 { color: #f2b84b; } .ipane .b4 { color: #ff8f85; } .ipane .hot { background: rgba(242, 184, 75, .28); border-radius: 2px; }

/* tasks */
.tasklist { list-style: none; margin: 8px 0 0; padding: 0; counter-reset: t; }
.tasklist li { position: relative; padding: 7px 0 7px 32px; border-top: 1px solid var(--line);
               counter-increment: t; }
.tasklist li::before { content: counter(t); position: absolute; left: 0; top: 7px; width: 21px;
                       height: 21px; border-radius: 50%; border: 1.5px solid var(--line);
                       display: grid; place-items: center; font: 600 11px/1 var(--mono);
                       color: var(--dim); }
.tasklist li.now::before { border-color: var(--accent); color: var(--accent); }
.tasklist li.done::before { content: "\\2713"; background: var(--good); border-color: var(--good);
                            color: var(--bg); }
.tasklist li.done { color: var(--dim); }
.tasklist li .hint { display: block; color: var(--dim); font-size: 12.5px; margin-top: 2px; }
.taskhead { font: 600 15.5px/1.3 var(--serif); margin: 0 0 4px; }
.taskhead a { color: var(--ink); text-decoration: none; }
.taskhead a:hover { color: var(--accent); }
.meter2 { height: 4px; background: var(--sunken); border-radius: 4px; overflow: hidden; margin: 8px 0 2px; }
.meter2 span { display: block; height: 100%; background: var(--good); width: 0; transition: width .3s; }
.done-banner { margin-top: 10px; padding: 9px 12px; border-radius: 10px;
               background: color-mix(in srgb, var(--good) 14%, var(--panel));
               border: 1px solid color-mix(in srgb, var(--good) 40%, var(--line)); }
.lessons { list-style: none; margin: 0; padding: 0; }
.lessons li { border-top: 1px solid var(--line); padding: 8px 0; }
.lessons li:first-child { border-top: 0; }
.lessons a { font-weight: 600; text-decoration: none; }
.lessons span { display: block; color: var(--dim); font: 11px/1.5 var(--mono); }

/* the dock and the status line */
.lab-dock { position: absolute; left: 50%; bottom: 14px; transform: translateX(-50%); z-index: 3;
            display: flex; gap: 4px; padding: 5px; border-radius: 14px;
            background: color-mix(in srgb, var(--panel) 84%, transparent);
            backdrop-filter: blur(14px); -webkit-backdrop-filter: blur(14px);
            border: 1px solid color-mix(in srgb, var(--line) 85%, transparent);
            box-shadow: 0 10px 34px rgba(0, 0, 0, .16); }
.lab-dock button { border: 0; background: none; color: var(--dim); cursor: pointer; border-radius: 10px;
                   height: 38px; min-width: 38px; padding: 0 10px; display: inline-flex;
                   align-items: center; gap: 7px; font: 550 12.5px/1 var(--sans); }
.lab-dock button:hover { color: var(--ink); background: var(--sunken); }
.lab-dock button:disabled { opacity: .38; cursor: default; background: none; }
.lab-dock button[hidden] { display: none; }
.lab-dock button[aria-pressed="true"] { color: var(--ink); background: var(--sunken);
                                        box-shadow: inset 0 0 0 1px var(--line); }
.lab-dock button.rec[aria-pressed="true"] { color: var(--bad); }
.lab-dock svg { width: 17px; height: 17px; fill: none; stroke: currentColor; stroke-width: 1.7;
                stroke-linecap: round; stroke-linejoin: round; flex: none; }
.lab-dock .sep { width: 1px; background: var(--line); margin: 6px 3px; }
.lab-dock .dock-fold svg + svg, .lab-dock .dock-fold span { display: none; }
.lab-dock.folded > :not(.dock-fold) { display: none; }
.lab-dock.folded .dock-fold svg + svg, .lab-dock.folded .dock-fold span { display: inline; }
.lab-dock.folded .dock-fold svg:first-child { display: none; }
.lab.dock-folded .lab-status { bottom: 62px; }
/* A menu in the bar (Show, Hardware): its button, and the popover it opens.
   The popover is in the top layer, so neither the bar's scrolling nor its
   transform clips it; lab.js sets where it sits. */
.lab-dock .dock-menu svg + svg { width: 12px; height: 12px; margin-left: -3px; opacity: .7; }
.lab-dock .dock-menu[aria-expanded="true"] { color: var(--ink); background: var(--sunken); }
.lab-dock .dock-menu.on { color: var(--ink); box-shadow: inset 0 -2px 0 var(--accent); }
.lab-dock .dock-pop { position: fixed; inset: auto; margin: 0; padding: 5px; min-width: 190px;
                      flex-direction: column; gap: 2px; color: var(--ink);
                      background: var(--panel); border: 1px solid var(--line); border-radius: 12px;
                      box-shadow: 0 12px 34px rgba(0, 0, 0, .22); }
.lab-dock .dock-pop:popover-open { display: flex; }
.lab-dock .dock-pop button { width: 100%; justify-content: flex-start; height: 36px; padding: 0 10px; }
.lab-dock .dock-pop button > span { flex: 1; text-align: left; }
.lab-dock .dock-pop button[aria-pressed="true"] { background: none; box-shadow: none; }
.lab-dock .dock-pop button:hover { background: var(--sunken); }
.lab-dock .dock-pop kbd { font: 600 10.5px/1 var(--mono); color: var(--dim); border: 1px solid var(--line);
                          border-radius: 4px; padding: 2px 5px; }
/* A switch shows its state as a tick box; a button that opens a panel or
   resets the view has none. */
.lab-dock .dock-pop button[aria-pressed]::after { content: ''; width: 15px; height: 15px; flex: none;
  border: 1.5px solid var(--line); border-radius: 4px; box-sizing: border-box; }
.lab-dock .dock-pop button[aria-pressed="true"]::after { border-color: var(--accent); background: var(--accent)
  url("data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 16 16'%3E%3Cpath d='M4 8.5l2.5 2.5L12 5.5' fill='none' stroke='white' stroke-width='2' stroke-linecap='round' stroke-linejoin='round'/%3E%3C/svg%3E")
  center / 100% no-repeat; }
.lab-dock .dock-pop button[data-toggle]::after { display: none; }
.lab-dock .dock-pop button[data-toggle][aria-pressed="true"] { background: var(--sunken); }
.lab-status { position: absolute; left: 50%; transform: translateX(-50%); bottom: 66px; z-index: 2;
              width: max-content; max-width: calc(100% - 2 * 368px); text-align: center;
              font: 11.5px/1.5 var(--mono); color: var(--dim); background: color-mix(in srgb, var(--panel) 70%, transparent);
              border-radius: 8px; padding: 5px 10px; border: 1px solid color-mix(in srgb, var(--line) 70%, transparent); }
.lab-status:empty { display: none; }
.lab-status b { color: var(--ink); font-weight: 600; }
.lab-status .warn { color: var(--warn); }
.lab-status .bad { color: var(--bad); }
.panel kbd { font: 600 10.5px/1 var(--mono); border: 1px solid var(--line); border-bottom-width: 2px;
              border-radius: 4px; padding: 1px 4px; background: var(--panel); color: var(--ink); }
.keys { color: var(--dim); font: 11px/1.9 var(--mono); margin: 8px 0 0; }
/* Hidden until the script has run; then each keeps its own display. */
#lab:not(.js) .js-only { display: none; }

@media (max-width: 1100px) {
  .lab-col { width: 280px; }
  .lab-status { max-width: calc(100% - 2 * 308px); }
}
@media (max-width: 899px) {
  /* A phone or a tablet: one column, one panel at a time (lab.js), a
     sheet over the bottom of the view. Two side columns would leave a
     strip of arm between them. The width is where the site's header
     folds to two rows. */
  .lab-col { width: auto; left: 10px; right: 10px; top: auto; bottom: 62px; max-height: 52%; }
  .lab-col.left { z-index: 3; }
  .lab-col .panel { max-height: 100%; }
  .col-grip, .panel-grip { display: none; }
  #lab:not(.inline) .panel > header { cursor: default; }
  /* The status line moves to the top of the view, one line: the sheet
     and the dock own the bottom. */
  .lab-status { top: 10px; bottom: auto; left: 10px; right: 10px; transform: none; width: auto;
                max-width: none; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  /* While loading, or after an error, the message sits above the sheet. */
  .lab-msg { top: 22%; }
  .lab:not([data-state="ready"]) .lab-msg { z-index: 4; }
  .lab-dock { bottom: 10px; max-width: calc(100% - 20px); overflow-x: auto; }
  .lab-dock button span { display: none; }
}
@media (max-width: 599px) {
  /* Every tool in one row on a phone: tighter buttons. */
  .lab-dock { gap: 1px; padding: 4px; }
  .lab-dock button { min-width: 34px; padding: 0 5px; }
  .lab-dock .sep { margin: 6px 1px; }
  .lab-dock .dock-menu svg + svg { display: none; }
}
@media (max-width: 420px) {
  .lab-dock button { min-width: 32px; padding: 0 4px; }
  .lab-dock svg { width: 16px; height: 16px; }
}
@FLOW@

/* --- inline, in a lesson: the view, a tab bar, then one panel at a time.
   #lab, an id, so these win over the full-page rules above, media
   queries included. */
#lab.inline { position: relative; display: block; overflow: hidden; margin: 14px 0 10px;
              border: 1px solid var(--line); border-radius: 14px; background: var(--panel); }
#lab.inline .lab-stage { position: relative; aspect-ratio: 16 / 10; min-height: 260px; max-height: 72vh;
  width: 100%; /* or a 260px minimum height widens it past its card on a phone */
  background:
    radial-gradient(ellipse at 50% 30%, color-mix(in srgb, var(--accent) 10%, transparent), transparent 65%),
    var(--bg); }
#lab.inline .lab-view { position: absolute; inset: 0; touch-action: pan-y; }
#lab.inline.active .lab-view { touch-action: none; }
#lab.inline .lab-msg { top: 50%; z-index: 1; }
#lab.inline[data-state="idle"] .bar { visibility: hidden; }
#lab.inline .lab-status { top: 10px; left: 10px; right: auto; bottom: auto; transform: none;
                          width: auto; max-width: calc(100% - 20px); white-space: nowrap;
                          overflow: hidden; text-overflow: ellipsis; text-align: left; }
#lab.inline .lab-hint { position: absolute; right: 10px; bottom: 10px; z-index: 2; pointer-events: none;
                        font: 11px/1.4 var(--mono); color: var(--dim); border-radius: 8px; padding: 4px 8px;
                        background: color-mix(in srgb, var(--panel) 78%, transparent);
                        border: 1px solid color-mix(in srgb, var(--line) 80%, transparent); }
#lab.inline.active .lab-hint, #lab.inline:not([data-state="ready"]) .lab-hint { display: none; }
#lab.inline .lab-dock { position: static; transform: none; display: flex; flex-wrap: wrap; max-width: none;
                        border-radius: 0; border: 0; border-top: 1px solid var(--line);
                        border-bottom: 1px solid var(--line); box-shadow: none; background: var(--sunken);
                        backdrop-filter: none; -webkit-backdrop-filter: none; overflow: visible; }
#lab.inline .lab-dock button span { display: inline; }
#lab.inline .lab-col { position: static; width: auto; max-height: none; display: block;
                       pointer-events: auto; }
#lab.inline .panel { border: 0; border-radius: 0; box-shadow: none; background: none;
                     backdrop-filter: none; -webkit-backdrop-filter: none; max-height: 460px; }
#lab.inline .panel > header { display: none; }
#lab.inline .panel .body { padding: 12px 16px 14px; font-size: 14.5px; }
#lab.inline .ipane { min-height: 0; }
.jrow .rng.flat { margin-left: 0; }
/* The overhead camera's picture: lab.js draws it into the canvas and puts
   this frame and its name over the same box. */
.cam-label { position: absolute; z-index: 1; pointer-events: none; box-sizing: border-box;
             border: 1px solid color-mix(in srgb, var(--accent) 45%, var(--line)); border-radius: 6px;
             font: 10.5px/1 var(--mono); color: var(--dim); padding: 5px 6px; }
.cam-label[hidden] { display: none; }
/* On the Lab page the frame is a handle: drag to move, corner to size. */
.cam-label.movable { pointer-events: auto; cursor: grab; touch-action: none; user-select: none; }
.cam-size { position: absolute; right: 0; bottom: 0; width: 16px; height: 16px; cursor: nwse-resize; }
.cam-size::after { content: ''; position: absolute; right: 3px; bottom: 3px; width: 8px; height: 8px;
                   border: solid var(--accent); border-width: 0 2px 2px 0; border-radius: 0 0 4px 0;
                   opacity: .45; }
.cam-label.movable:hover .cam-size::after { opacity: .9; }
@media (max-width: 899px) { .cam-label.movable { pointer-events: none; } .cam-size { display: none; } }
/* In a lesson the inset is top right: the status line stops short of it. */
#lab.inline .lab-stage:has(.cam-label:not([hidden])) .lab-status {
  max-width: calc(100% - max(112px, min(320px, 30%)) - 30px); }
/* Front page: a card per stage under the simulation, which shows that
   stage's finished scene. Without JavaScript only their links work. */
.stage-cards { list-style: none; padding: 0; margin: 14px 0 26px; display: grid;
               grid-template-columns: repeat(auto-fit, minmax(240px, 1fr)); gap: 10px; }
.stage-cards li { display: flex; flex-direction: column; border: 1px solid var(--line);
                  border-radius: 10px; background: var(--panel); overflow: hidden; }
.stage-card { all: unset; box-sizing: border-box; cursor: pointer; flex: 1; position: relative;
              display: flex; flex-direction: column; justify-content: flex-start;
              padding: 12px 14px 8px 48px; font-size: 14px; color: var(--dim); }
.stage-card .n { position: absolute; left: 14px; top: 12px; font: 600 13px/1.7 var(--mono);
                 color: var(--violet); }
.stage-card b { display: block; color: var(--ink); font: 600 16px/1.4 var(--serif); }
.stage-card:hover { background: var(--sunken); }
.stage-card:focus-visible { outline: 2px solid var(--accent); outline-offset: -2px; }
.stage-cards li:has([aria-pressed="true"]) { border-color: var(--accent);
  box-shadow: 0 0 0 1px var(--accent) inset; }
.stage-cards a { font-size: 13px; padding: 0 14px 10px 48px; }
html:not(.js) .stage-card { cursor: default; }
/* Home page: six stages as a 3 x 2 grid of titles, inside the course card. */
.stage-cards.compact { grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 8px; margin: 6px 0 0; }
.stage-cards.compact .stage-card { padding: 10px 12px 2px 42px; }
.stage-cards.compact .stage-card .n { left: 12px; top: 10px; }
.stage-cards.compact .stage-card b { font-size: 15px; }
.stage-cards.compact a { padding: 0 12px 8px 42px; font-size: 12.5px; }
@media (max-width: 599px) { .stage-cards.compact { grid-template-columns: 1fr 1fr; } }
@media (max-width: 599px) {
  /* On a phone the cards are a list to pick from: two to a row, titles only. */
  .stage-cards { grid-template-columns: 1fr 1fr; gap: 8px; }
  .stage-card { padding: 10px 10px 4px 38px; }
  .stage-card .n { left: 10px; top: 10px; }
  .stage-card b { font-size: 15px; }
  .stage-card > span:not(.n) { display: none; }
  .stage-cards a { padding: 0 10px 8px 38px; }
}
/* The sorting scene's prompt: a strip under the view, never over the arm. */
.sort-prompt { padding: 10px 16px 10px; font-size: 13.5px; border-top: 1px solid var(--line);
               background: color-mix(in srgb, var(--accent) 6%, var(--panel)); }
.sort-prompt form, .sort-prompt .plan, .sort-prompt .row { max-width: 640px; }
.sort-prompt .lbl { font: 600 10.5px/1.4 var(--mono); color: var(--accent); letter-spacing: .06em;
                    text-transform: uppercase; }
.sort-prompt q { display: block; color: var(--ink); font: 600 15px/1.4 var(--serif); quotes: none; }
.sort-prompt .row { display: flex; align-items: center; gap: 8px; margin-top: 6px;
                    color: var(--dim); font: 11.5px/1.4 var(--mono); }
.sort-prompt .row span { flex: 1; }
.sort-prompt .row.done span { color: var(--ok, #3fb950); }
.sort-prompt form { display: flex; gap: 6px; margin-top: 6px; }
.sort-prompt input { flex: 1; min-width: 0; font: 13px/1.3 var(--sans, inherit); padding: 4px 8px;
                     border: 1px solid var(--line); border-radius: 8px; background: var(--bg); color: var(--ink); }
.sort-prompt .plan { margin-top: 4px; color: var(--dim); font: 11.5px/1.4 var(--mono); }
.sort-prompt .plan.bad { color: var(--warn, #d29922); }
.sort-prompt .who { margin-top: 4px; color: var(--dim); font-size: 11.5px; }
.sort-prompt button.go { background: var(--accent); color: var(--bg); border-color: var(--accent); font-weight: 650; }
.sort-prompt button { font: inherit; padding: 2px 8px; border-radius: 999px; cursor: pointer;
                      border: 1px solid var(--line); background: var(--sunken); color: var(--ink); }
/* The Code view: a trace, one span a layer, newest action on top. */
.trace-head { display: flex; align-items: baseline; gap: 8px; margin: 0 0 8px; }
.trace-head b { font: 600 14.5px/1.3 var(--serif); }
.trace-head span { color: var(--dim); font: 11px/1.4 var(--mono); }
.dbg-toggle { display: flex; gap: 7px; align-items: center; margin: 0 0 8px; font-weight: 600;
              font-size: 13px; cursor: pointer; }
.dbg-bar { display: flex; flex-wrap: wrap; gap: 6px; margin: 0 0 8px; }
.dbg-bar button, button.dbg-open { font: 600 12.5px/1 var(--sans, inherit); padding: 7px 11px;
              border-radius: 999px; border: 1px solid var(--line); background: var(--sunken);
              color: var(--ink); cursor: pointer; }
.dbg-bar button.go { background: var(--accent); border-color: var(--accent); color: var(--bg); }
.dbg-bar button:disabled { opacity: .45; cursor: default; }
.dbg-state { margin: 0 0 8px; font-size: 13px; padding: 6px 10px; border-radius: 8px;
             border: 1px solid var(--line); }
.dbg-state.paused { border-color: #c98a1b; background: color-mix(in srgb, #c98a1b 12%, transparent); }
.dbg-code { margin: 0 0 8px; padding: 6px 0; overflow-x: auto; border: 1px solid var(--line);
            border-radius: 8px; background: var(--bg); font: 11.5px/1.65 var(--mono); }
.dbg-code span.row { display: block; white-space: pre; padding: 0 10px 0 0; width: max-content;
                     min-width: 100%; box-sizing: border-box; }
.dbg-code .ln { display: inline-block; width: 4.2em; padding-right: 10px; text-align: right;
                color: var(--dim); user-select: none; }
.dbg-code span.row.cur { background: color-mix(in srgb, #f2c14e 28%, transparent); }
.dbg-code span.row.cur .ln::before { content: "\\25B6 "; color: #c98a1b; }
.dbg-vars { display: table; width: 100%; border-collapse: collapse; font: 11.5px/1.5 var(--mono); margin: 0 0 10px; }
.dbg-vars th, .dbg-vars td { text-align: left; vertical-align: top; padding: 3px 8px 3px 0;
                             border-bottom: 1px solid var(--line); overflow-wrap: anywhere; }
.dbg-vars th { font: 600 11.5px/1.5 var(--mono); color: var(--violet); text-transform: none;
               letter-spacing: 0; }
.dbg-vars tr.new td, .dbg-vars tr.new th { background: color-mix(in srgb, var(--accent) 10%, transparent); }
.dbg-path { list-style: none; margin: 0 0 8px; padding: 0; }
.dbg-path li { margin: 2px 0; }
.dbg-path button { all: unset; box-sizing: border-box; display: block; width: 100%; cursor: pointer;
                   padding: 4px 8px; border-radius: 7px; font: 12px/1.45 var(--mono); color: var(--dim);
                   border-left: 3px solid var(--line); overflow-wrap: anywhere; }
.dbg-path button:hover { background: var(--sunken); }
.dbg-path button:focus-visible { outline: 2px solid var(--accent); }
.dbg-path button[aria-current="step"] { color: var(--ink); border-left-color: #c98a1b;
                                        background: var(--sunken); }
.dbg-path button:disabled { cursor: default; opacity: .55; }
/* The panel's body is a flex column in places: code and variables keep
   their height, and the panel scrolls, rather than squashing them. */
.dbg-code, .dbg-vars, .dbg-bar, .dbg-state, .dbg-path { flex: none; }
#lab:not(.inline).debugging .lab-col:has(#p-code:not([hidden])) { width: min(520px, 46vw); }
.spans { list-style: none; margin: 0; padding: 0 0 0 14px; border-left: 2px solid
         color-mix(in srgb, var(--accent) 45%, var(--line)); }
.spans > li { position: relative; margin: 0 0 10px; }
.spans > li::before { content: ""; position: absolute; left: -20px; top: 6px; width: 10px; height: 10px;
                      border-radius: 50%; background: var(--panel); border: 2px solid var(--accent); }
.span-head { display: flex; flex-wrap: wrap; align-items: baseline; gap: 4px 8px; font-size: 13px; }
.span-head .layer { font: 600 10.5px/1.6 var(--mono); text-transform: uppercase; letter-spacing: .08em;
                    color: var(--violet); }
.span-head a { font: 12px/1.5 var(--mono); }
.span-head code { font-size: 12px; }
.span-note { margin: 2px 0 4px; font-size: 13px; color: var(--ink); overflow-wrap: anywhere; }
.spans details, .tests details, #p-board details { margin: 4px 0 0; padding: 0 10px; border-radius: 8px; }
.spans details > summary, .tests details > summary, #p-board details > summary {
                                                       padding: 6px 0 6px 24px; font: 500 12px/1.4 var(--mono);
                                                       color: var(--dim); }
.spans details > summary::before, .tests details > summary::before, #p-board details > summary::before { top: 6px; }
pre.code { margin: 0 0 8px; padding: 8px 10px; border-radius: 8px; background: var(--term); color: var(--term-ink);
           font: 11.5px/1.5 var(--mono); overflow-x: auto; border-left: 0; white-space: pre; }
pre.code .ln { color: #6b7690; display: inline-block; min-width: 3.2em; user-select: none; }
.code-honest { color: var(--dim); font: 11px/1.5 var(--mono); margin: 10px 0 0; }
.tests { list-style: none; margin: 4px 0 12px; padding: 0; }
.tests > li { border: 1px solid var(--line); border-radius: 10px; padding: 8px 10px; margin: 0 0 8px; }
.tests .verdict { font: 600 11px/1.6 var(--mono); padding: 0 7px; border-radius: 999px; margin-left: 6px;
                  border: 1px solid var(--line); color: var(--dim); }
.tests .verdict.pass { color: var(--good); border-color: color-mix(in srgb, var(--good) 50%, var(--line)); }
/* A new trace waiting in a closed Code panel. */
.lab-dock button.fresh { box-shadow: inset 0 -2px 0 var(--accent); }
.code-section { font: 600 10.5px/1.4 var(--mono); text-transform: uppercase; letter-spacing: .1em;
                color: var(--dim); margin: 0 0 6px; }
/* Game mode's key card: over the view, out of the panels' way. */
.game-hud { position: absolute; z-index: 2; left: 50%; transform: translateX(-50%); bottom: 104px;
            display: flex; flex-wrap: wrap; justify-content: center; gap: 4px 12px;
            width: max-content; max-width: min(640px, calc(100% - 2 * 368px));
            font: 11px/1.9 var(--mono); color: var(--dim); padding: 6px 12px; border-radius: 10px;
            background: color-mix(in srgb, var(--panel) 82%, transparent);
            border: 1px solid color-mix(in srgb, var(--accent) 40%, var(--line)); }
.game-hud[hidden] { display: none; }
.game-hud b { color: var(--accent); width: 100%; text-align: center; font-weight: 600; }
.game-hud kbd { font: 600 10.5px/1 var(--mono); border: 1px solid var(--line); border-bottom-width: 2px;
                border-radius: 4px; padding: 1px 5px; margin-right: 2px; background: var(--panel); color: var(--ink); }
.game-hud kbd.on { border-color: var(--accent); color: var(--accent); }
.game-hud .ax.x { color: #ff7a72; } .game-hud .ax.y { color: #3fbf6f; } .game-hud .ax.z { color: #5b8fff; }
#lab.inline .game-hud { left: 10px; right: 10px; bottom: 10px; transform: none; max-width: none;
                        width: auto; justify-content: flex-start; }
@media (max-width: 1100px) { .game-hud { max-width: calc(100% - 2 * 308px); } }
@media (max-width: 899px) { #lab:not(.inline) .game-hud { top: 48px; bottom: auto; max-width: calc(100% - 20px); } }
#lab.inline .lab-hint { left: 10px; right: auto; }
@media (max-width: 480px) { #lab.inline .lab-dock button span { display: none; } }
/* A menu's items keep their names however narrow the bar is. */
#lab .lab-dock .dock-pop button span { display: inline; }
#lab.inline .lab-col .panel + .panel, #lab.inline .lab-col.right { border-top: 1px solid var(--line); }
/* A front page's simulation with room to spare: the view on the left, and
   the prompt, the tool bar and the open panel in a column on its right,
   rather than stacked under it. The block's own width decides, so a
   narrow column keeps the stacked layout whatever the window. */
.stage-sim { container-type: inline-size; }
@container (min-width: 860px) {
  #lab.inline { display: grid; grid-template-columns: minmax(0, 1fr) 320px;
                grid-template-rows: repeat(4, auto) 1fr; align-items: start; }
  #lab.inline > * { grid-column: 2; min-width: 0; }
  #lab.inline > .lab-stage { grid-column: 1; grid-row: 1 / -1; align-self: stretch;
                             aspect-ratio: 16 / 11; max-height: 78vh;
                             border-right: 1px solid var(--line); }
  #lab.inline .sort-prompt { border-top: 0; border-bottom: 1px solid var(--line); }
  #lab.inline .sort-prompt form, #lab.inline .sort-prompt .plan,
  #lab.inline .sort-prompt .row { max-width: none; }
  #lab.inline .lab-dock { border-top: 0; }
  #lab.inline .lab-dock .sep { display: none; }
  #lab.inline .lab-col .panel .body { font-size: 14px; }
  #lab.inline .panel { max-height: none; }
  /* Stepping needs room for code: half the width, and the panel scrolls in
     itself so the view beside it does not grow a gap under it. */
  #lab.inline.debugging { grid-template-columns: minmax(0, 1fr) minmax(0, 1fr); }
  #lab.inline.debugging #p-code { max-height: 620px; }
  #lab.inline.debugging #p-code .body { overflow-y: auto; min-height: 0; }
}
.labintro { margin-bottom: 0; }
.labintro + .labnote { margin-top: 4px; }
"""

#: The lab as a plain page, panels one under another: for a reader without
#: JavaScript (inside <noscript>, so it applies only then) and for a copy
#: built without the lab (`#lab.flow`). Floating panels need the script to
#: keep one open at a time; without it they would sit on top of each other.
FLOW = """
body.lab@FLOWBODY@ { height: auto; overflow: visible; }
@SEL@ { overflow: visible; display: flex; flex-direction: column; gap: 14px;
        padding: 18px 14px 40px; background: var(--bg); }
@SEL@ .lab-view, @SEL@ .lab-loading { display: none; }
@SEL@ .lab-msg, @SEL@ .lab-col { position: static; transform: none; width: min(720px, 100%);
                                margin: 0 auto; max-height: none; pointer-events: auto; }
@SEL@ .lab-msg { text-align: left; color: var(--ink); }
@SEL@ .lab-col { display: flex; flex-direction: column; gap: 14px; }
@SEL@ .panel { max-height: none; }
"""
LAB_STYLE = LAB_STYLE.replace('@FLOW@', FLOW.replace('@FLOWBODY@', '.lab-flow')
                              .replace('@SEL@', '#lab.flow'))
NOSCRIPT_STYLE = ('<noscript><style>'
                  + FLOW.replace('@FLOWBODY@', '').replace('@SEL@', '#lab')
                  + '</style></noscript>')
#: In a lesson the block is already a plain stack; without a script there
#: is no view to show, only the panels.
INLINE_NOSCRIPT_STYLE = ('<noscript><style>#lab.inline .lab-stage { display: none; }'
                         '</style></noscript>')

#: The dock's icons: 24-unit line drawings, coloured by the stylesheet.
ICONS = {
    'tasks': '<path d="M9 6h11M9 12h11M9 18h11"/><path d="M4 6l1 1 2-2M4 12l1 1 2-2M4 18l1 1 2-2"/>',
    # The real chess board: a corner of its squares.
    'board': '<path d="M4 4h16v16H4z"/><g fill="currentColor" stroke="none"><path d="M4 4h5.3v5.3H4z'
             'M14.7 4H20v5.3h-5.3zM9.3 9.3h5.4v5.4H9.3zM4 14.7h5.3V20H4zM14.7 14.7H20V20h-5.3z"/></g>',
    'joints': '<path d="M4 7h10M18 7h2M4 17h4M12 17h8"/><circle cx="16" cy="7" r="2"/><circle cx="10" cy="17" r="2"/>',
    'inspect': '<path d="M4 5h16v14H4z"/><path d="M7 9l3 3-3 3M12 15h5"/>',
    'rec': '<circle cx="12" cy="12" r="6"/>',
    'play': '<path d="M8 5l11 7-11 7z"/>',
    'view': '<path d="M3 12a9 9 0 1 0 3-6.7"/><path d="M3 4v4h4"/>',
    # A video camera turned to look straight down: the overhead camera.
    # Solid, like the usual video-camera glyph; outlined it reads as a monitor.
    'camera': '<g fill="currentColor"><rect x="6.5" y="2" width="11" height="12.5" rx="2.4"/>'
              '<path d="M10.5 16.5h3l4.5 5.5H6z"/></g>',
    # The usual camera: the Real camera panel, a camera the student holds.
    'webcam': '<path d="M3.5 8.5A1.5 1.5 0 0 1 5 7h2.5l1.8-2.5h5.4L16.5 7H19a1.5 1.5 0 0 1 1.5 1.5v9'
              'A1.5 1.5 0 0 1 19 19H5a1.5 1.5 0 0 1-1.5-1.5z"/><circle cx="12" cy="12.8" r="3.4"/>',
    'fold': '<path d="M6 9l6 6 6-6"/>',
    'tools': '<path d="M4 7h16M4 12h16M4 17h16"/>',
    'code': '<path d="M8 8l-4 4 4 4M16 8l4 4-4 4M14 5l-4 14"/>',
    'arm': '<path d="M9 3v6M15 3v6M7 9h10v3a5 5 0 0 1-10 0z"/><path d="M12 17v4"/>',
    'leader': '<path d="M5 20h5M7.5 20v-6l5-5 4 2"/><circle cx="7.5" cy="14" r="1.6"/>'
              '<circle cx="12.5" cy="9" r="1.6"/><path d="M16.5 11l2.5-2.5"/>',
    'game': '<path d="M7 9h10a4 4 0 0 1 4 4v1a3 3 0 0 1-5.4 1.8L14 14h-4l-1.6 1.8A3 3 0 0 1 3 14v-1a4 4 0 0 1 4-4z"/><path d="M8 11v3M6.5 12.5h3"/><circle cx="16" cy="12" r=".6"/><circle cx="18" cy="13.5" r=".6"/>',
    # A controller seen from above: two grips, two sticks.
    'pad': '<path d="M8 7h8a5 5 0 0 1 5 5v3.5a2.5 2.5 0 0 1-4.6 1.4L15 15H9l-1.4 1.9A2.5 2.5 0 0 1 3 15.5V12'
           'a5 5 0 0 1 5-5z"/><circle cx="9" cy="11.5" r="1.7"/><circle cx="15" cy="11.5" r="1.7"/>',
    'clamp': '<path d="M18 5H7v14h5"/><path d="M18 5v4M15 13v7M12 13h6"/>',
    'wrist_cam': '<rect x="4" y="8" width="12" height="10" rx="2"/><circle cx="10" cy="13" r="2.5"/>'
                 '<path d="M16 11l4-2v8l-4-2"/><path d="M8 8V5h4v3"/>',
    # Reach: an arc swept from a pivot, as the arm sweeps its workspace.
    'reach': '<path d="M5 19a14 14 0 0 1 14-14"/><path d="M5 19l9.5-9.5"/><circle cx="5" cy="19" r="1.6"/>',
    # The Show menu: what the 3D view shows, in layers.
    'layers': '<path d="M12 4l9 4.5-9 4.5-9-4.5z"/><path d="M3 13l9 4.5 9-4.5"/>',
    # The Hardware menu: a chip, for the real things on a cable.
    'chip': '<rect x="7" y="7" width="10" height="10" rx="1.5"/><path d="M10 7V4M14 7V4M10 20v-3M14 20v-3'
            'M7 10H4M7 14H4M20 10h-3M20 14h-3"/>',
    # A menu opens upward, out of the bar at the foot of the view.
    'caret': '<path d="M8 14l4-4 4 4"/>',
}


def fitted_shown(model, have):
    """The model's fitted parts that this scene has: {name: part}."""
    return {name: part for name, part in ((model or {}).get('fitted') or {}).items()
            if name in have}


def icon(name):
    """One of the dock's icons as inline SVG."""
    return f'<svg viewBox="0 0 24 24" aria-hidden="true">{ICONS[name]}</svg>'


def key_hint(key):
    """A menu item's keyboard shortcut, shown beside its name."""
    return f'<kbd aria-hidden="true">{key}</kbd>'


def dock_menu(key, label, icon_name, title, items):
    """A dock button that opens a small menu of other dock buttons.

    The menu is a popover, so it opens above the bar however the bar is
    clipped; lab.js places it next to its button. The items keep their
    own data- attributes, so they work exactly as they did in the bar.
    """
    pop = f'dock-{key}'
    return (f'<button class="dock-menu" popovertarget="{pop}" aria-expanded="false" '
            f'aria-label="{label}" title="{title}">{icon(icon_name)}<span>{label}</span>'
            f'{icon("caret")}</button>'
            f'<div class="dock-pop" id="{pop}" popover role="group" aria-label="{label}">'
            + ''.join(items) + '</div>')


def _deg(radians):
    return f'{math.degrees(radians):+.0f}&deg;'


def lab_body(meta, model, tasks, esc, inline, built, why='', mode='page',
             scene=None, lesson=None, about=None, flow_href=''):
    """
    The lab's HTML, for the Lab page (`mode='page'`, every feature) or for
    one lesson (`mode='inline'`, that lesson's scene and its tasks).

    The panels are written here, not by the script, so a reader without
    JavaScript still gets the robot's joints, their ranges and poses, and
    the tasks, written out -- just nothing that moves. A panel or button
    for a feature the scene does not have is not written at all.
    """
    robot = meta['robot']
    inline_mode = mode == 'inline'
    # The Lab page has every feature but a stage's finished-scene ones
    # (`sort`): its panels own the corners the prompt would sit in.
    have = set(FEATURES) - set(FINAL_ONLY) if scene is None else set(scene)
    # In a lesson the panels' headings are h3, so the page's outline lists
    # the lesson's sections, not the simulation's tabs.
    hx = 'h3' if inline_mode else 'h2'
    lab_tasks = lesson.get('lab') if lesson and isinstance(lesson.get('lab'), dict) else None
    panes = [p for p in INSPECTOR if p in have]
    # The code a lesson shows (its `lab: code:`), or on the Lab page every
    # trace: '*'. Rendered by lab.js from lab.json.
    code_ids = ['*']
    if inline_mode:
        # A lesson's own tests, and every trace wherever the arm can be
        # moved: the debugger is for whatever the reader just did.
        listed = (lab_tasks or {}).get('code') or []
        code_ids = (['*'] if have & {'sliders', 'teleop'} else []) + listed
    joints_panel = model and have & {'sliders', 'teleop'}
    # The real arm: the Lab page only, never a lesson, and only a robot
    # whose profile names its bus servos and their bus.
    real_arm = bool(not inline_mode and model and model.get('bus') and model.get('servos'))
    # The Lab page's Real camera panel: a robot with a camera, on the Lab
    # page (a lesson's scene has no room for a second picture).
    real_camera = bool(not inline_mode and model and model.get('camera'))
    classes = 'lab' + (' inline' if inline_mode else '') + ('' if built else ' flow')
    state = ('idle' if inline_mode else 'loading') if built else 'off'
    attrs = f' data-scene="{" ".join(n for n in FEATURES if n in have)}"'
    if code_ids:
        attrs += f' data-code="{esc(" ".join(code_ids))}"'
    if lab_tasks:
        attrs += f' data-task="{esc(lesson["id"])}"'
    parts = [f'<div class="{classes}" id="lab" data-state="{state}"{attrs}>']
    if built and inline_mode:
        parts.append('<noscript><p class="labnote">The simulation needs JavaScript; '
                     'the joints and the tasks are below, written out.</p></noscript>')
    parts.append('<div class="lab-stage"><div class="lab-view" id="lab-view"></div>'
                 '<div class="lab-msg" id="lab-msg">')
    if built and inline_mode:
        parts.append(f'<p class="lab-loading" id="lab-progress-text">The {esc(robot["name"])} '
                     f'loads as you reach it.</p>'
                     '<div class="bar lab-loading"><span id="lab-progress"></span></div>')
    elif built:
        # The loading line shows from the first paint, while three.js
        # downloads; NOSCRIPT_STYLE hides it from a reader without scripts.
        parts.append('<noscript><p><b>The lab is a 3D simulation, and it needs '
                     'JavaScript.</b> Everything else on this site works without it. '
                     'Below are the arm\'s joints, their ranges and poses, and the '
                     'lessons that have lab tasks: each links to its lesson, where '
                     'the tasks are written out.</p></noscript>'
                     f'<p class="lab-loading" id="lab-progress-text">Loading the '
                     f'{esc(robot["name"])}&hellip;</p>'
                     '<div class="bar lab-loading"><span id="lab-progress"></span></div>')
    else:
        parts.append(f'<p><b>This copy of the site was built without the lab.</b> {why} '
                     'Run <code>make so101-fetch</code> and <code>make lab-fetch</code>, '
                     'then <code>make site</code>.</p>')
    parts.append('</div>')
    if built:
        # The status line changes with every key, so it is not a live
        # region; what is worth hearing goes to the one below, once.
        parts.append('<div class="lab-status js-only" id="lab-status"></div>'
                     '<div class="vh" id="lab-announce" aria-live="polite"></div>')
        if inline_mode:
            hint = ('click to drive &middot; drag to turn' if have & {'sliders', 'teleop'}
                    else 'click, then drag to turn')
            parts.append(f'<p class="lab-hint js-only" aria-hidden="true">{hint}</p>')
        if 'teleop' in have:
            # Game mode's keys, shown while it is on.
            parts.append(
                '<div class="game-hud vh" id="game-hud" hidden>'
                '<b>Game mode: move the gripper. Hold to move, let go to stop.</b>'
                '<span class="ax x"><kbd>&uarr;</kbd><kbd>&darr;</kbd> X forward / back</span>'
                '<span class="ax y"><kbd>&larr;</kbd><kbd>&rarr;</kbd> Y left / right</span>'
                '<span class="ax z"><kbd>W</kbd><kbd>S</kbd> Z up / down</span>'
                '<span><kbd>Q</kbd><kbd>E</kbd> tilt</span>'
                '<span><kbd>A</kbd><kbd>D</kbd> roll</span>'
                '<span><kbd>Space</kbd> grip</span>'
                '<span><kbd>Shift</kbd> fast</span>'
                '<span><kbd>H</kbd> home</span>'
                '<span><kbd>K</kbd> hide or show this guide and the frames</span>'
                '<span><kbd>G</kbd> back to <code>make drive</code> keys</span>'
                '</div>')
    parts.append('</div>')

    if built:
        buttons = []
        if not inline_mode or lab_tasks:
            buttons.append(f'<button data-toggle="p-tasks" aria-pressed="true" aria-label="Tasks">'
                           f'{icon("tasks")}<span>{"Tasks" if lab_tasks or not inline_mode else "About"}</span></button>')
        else:
            buttons.append(f'<button data-toggle="p-tasks" aria-pressed="true" aria-label="About this scene">'
                           f'{icon("tasks")}<span>About</span></button>')
        if not inline_mode:     # shown for lab.html?board=real alone, in the tasks' place (lab.js, board.js)
            buttons.append(f'<button data-toggle="p-board" aria-pressed="true" aria-label="Board" hidden>'
                           f'{icon("board")}<span>Board</span></button>')
        if joints_panel:
            buttons.append(f'<button data-toggle="p-joints" aria-pressed="{str(not inline_mode).lower()}" '
                           f'aria-label="Joints">{icon("joints")}<span>Joints</span></button>')
        if panes:
            buttons.append(f'<button data-toggle="p-inspect" aria-pressed="false" aria-label="Inspect">'
                           f'{icon("inspect")}<span>Inspect</span></button>')
        if code_ids:
            buttons.append(f'<button data-toggle="p-code" aria-pressed="false" aria-label="Code">'
                           f'{icon("code")}<span>Code</span></button>')
        # The real hardware: the Lab page's panels for a real arm, a leader
        # arm and a real camera. Most visits use none of them, so with more
        # than one they share a menu at the end of the bar.
        hardware = []
        if real_arm:
            hardware.append(f'<button data-toggle="p-arm" aria-pressed="false" aria-label="Real arm" '
                            f'title="Connect a real {esc(robot['name'])} over USB">{icon("arm")}'
                            f'<span>Real arm</span></button>')
            hardware.append(f'<button data-toggle="p-leader" aria-pressed="false" aria-label="Leader arm" '
                            f'title="Connect a leader arm: the sim, and an armed follower, copy it">'
                            f'{icon("leader")}<span>Leader arm</span></button>')
            hardware.append('<button data-toggle="p-pad" aria-pressed="false" aria-label="Controller" '
                            'title="A PlayStation or other game controller: drive the sim, and an armed arm">'
                            f'{icon("pad")}<span>Controller</span></button>')
        if real_camera:
            hardware.append('<button data-toggle="p-webcam" aria-pressed="false" aria-label="Real camera" '
                            'title="A real camera\'s picture: your laptop\'s, a phone\'s or a webcam">'
                            f'{icon("webcam")}<span>Real camera</span></button>')
        tools = []
        # The View menu: the controls card (game mode: keys, or a
        # controller, move the tip), where the arm can reach, the top
        # view, any fitted part, and putting the camera back. (The frames
        # are the floor card's own eye, in game mode, and F.)
        show = []
        if 'teleop' in have:
            show.append(f'<button data-game aria-pressed="false" aria-label="Controls" '
                        f'title="Controls: hold keys, or use a controller, to move the tip (G)">'
                        f'{icon("game")}<span>Controls</span>{key_hint("G")}</button>')
        show += [f'<button data-reach aria-pressed="false" aria-label="Reach" '
                f'title="Where the tool can reach, within the joints\' limits as they are now">'
                f'{icon("reach")}<span>Reach</span></button>']
        if 'camera' in have:
            show.append(f'<button data-camera aria-pressed="{str(inline_mode).lower()}" aria-label="Top view" '
                        f'title="The overhead camera\'s picture">{icon("camera")}<span>Top view</span></button>')
        for name, part in fitted_shown(model, have).items():
            show.append(f'<button data-fitted="{esc(name)}" aria-pressed="true" '
                        f'aria-label="{esc(part["label"])}" title="{esc(part["title"])}: '
                        f'on the arm, or taken off">{icon(name)}<span>{esc(part["label"])}</span>'
                        f'</button>')
            if (part.get('camera') and name == 'wrist_cam'):
                show.append(f'<button data-wrist-view aria-pressed="false" aria-label="Wrist view" '
                            f'title="The wrist camera\'s picture">{icon("camera")}<span>Wrist view</span></button>')
        view = (f'<button data-reset aria-label="Reset the view" title="Reset the camera (V)">'
                f'{icon("view")}<span>Reset view</span>{key_hint("V")}</button>')
        tools.append(dock_menu('show', 'View', 'layers', 'The controls card and what the 3D view shows', show + [view]))
        rec = []
        if 'record' in have:
            rec = [f'<button class="rec" data-record aria-pressed="false" aria-label="Record" '
                   f'title="Record: the sim\'s motion, and an episode when the real arm is armed (✕)">{icon("rec")}<span>Record</span></button>',
                   f'<button data-replay disabled aria-label="Replay" title="Replay the recording">'
                   f'{icon("play")}<span>Replay</span></button>']
            # On the Lab page with a real arm: where episodes go, and the
            # cameras. The same recorder: Record above starts it either way.
            if real_arm:
                rec.append('<button data-toggle="p-record" aria-pressed="false" aria-label="Dataset" '
                           'title="Where the real arm\'s episodes go, the task and the cameras">'
                           f'{icon("tasks")}<span>Dataset</span></button>')
        # aria-label on each: on a phone the words are hidden and the
        # icon alone is left, which has no name of its own.
        # On the Lab page the tool bar folds away to one button, so it
        # stops covering the arm (lab.js keeps the choice).
        fold = ('' if inline_mode else
                f'<i class="sep"></i><button class="dock-fold" data-fold aria-expanded="true" '
                f'aria-label="Hide the tool bar" title="Hide the tool bar">{icon("fold")}'
                f'{icon("tools")}<span>Tools</span></button>')
        if len(hardware) > 1:
            hardware = [dock_menu('hardware', 'Hardware', 'chip',
                                  'A real arm, a leader arm, a controller or a real camera', hardware)]
        parts.append('<nav class="lab-dock js-only" aria-label="Lab tools">' + ''.join(buttons)
                     + '<i class="sep"></i>' + ''.join(tools)
                     + ('<i class="sep"></i>' + ''.join(rec) if rec else '')
                     + ('<i class="sep"></i>' + ''.join(hardware) if hardware else '')
                     + fold + '</nav>')

    # Left: the task, the scene, or the list of lessons that have tasks.
    parts.append('<div class="lab-col left">')
    parts.append('<section class="panel" id="p-tasks" aria-labelledby="h-tasks">'
                 f'<header><{hx} id="h-tasks">{"Lab tasks" if not inline_mode else "About" if about else "In this lesson"}</{hx}>'
                 '<button class="x js-only" data-close="p-tasks" aria-label="Close">&times;</button>'
                 '</header><div class="body" id="tasks-body">')
    if inline_mode and lab_tasks:
        items = ''.join(f'<li>{inline(t["do"])}</li>' for t in lab_tasks['tasks'])
        parts.append(f'<ol class="labtasks">{items}</ol>')
    elif inline_mode and about:
        parts.append(about)
    elif inline_mode:
        parts.append('<p>Free play: nothing to tick off in this lesson. Turn the arm, '
                     'and try what the lesson describes.</p>')
    elif tasks:
        parts.append('<p>Each lesson below has tasks the lab checks as you go, '
                     'one after another. Pick one, or just drive.</p><ul class="lessons">')
        for lid, task in tasks.items():
            # To the lesson's own list of the tasks; lab.js points it at
            # lab.html?task=... instead, where it can check them.
            parts.append(f'<li><a href="lesson-{esc(lid)}.html#in-the-simulation" '
                         f'data-task="{esc(lid)}">{esc(task["title"])}</a>'
                         f'<span>{esc(task["stage"])} &middot; {len(task["tasks"])} tasks</span></li>')
        parts.append('</ul>')
    else:
        parts.append('<p>No lesson has lab tasks yet.</p>')
    parts.append('</div></section></div>')

    # Right: joints and poses, then the inspector.
    parts.append('<div class="lab-col right">')
    if joints_panel:
        teleop = 'teleop' in have
        parts.append('<section class="panel" id="p-joints" aria-labelledby="h-joints"'
                     f'{" hidden" if inline_mode else ""}>'
                     f'<header><{hx} id="h-joints">Joints &middot; {esc(model["name"])}</{hx}>'
                     '<button class="x js-only" data-close="p-joints" aria-label="Close">&times;</button>'
                     '</header><div class="body">')
        limits = {j['name']: j for j in model['joints']}
        rows = model['arm']['joints'] + [model['gripper']['joint']]
        # A fitted part narrows the joints it stops: written under each.
        fitted = fitted_shown(model, have)
        steps = len(model.get('teleop', {}).get('jog_steps', ())) or 4
        if teleop:
            # The step size and the base: the teleop's - + and w a s d keys.
            parts.append(
                '<div class="jogbar">'
                '<span class="grp" role="group" aria-label="Jog step">step '
                '<button class="tiny" data-speed="-1" aria-label="Smaller step" disabled>&minus;</button>'
                f'<output id="lab-step" aria-live="off">2 of {steps}</output>'
                '<button class="tiny" data-speed="1" aria-label="Larger step" disabled>+</button></span>'
                '<span class="grp" role="group" aria-label="Base">base '
                '<button class="tiny" data-base="w" aria-label="Base forward" disabled>&#9650;</button>'
                '<button class="tiny" data-base="s" aria-label="Base back" disabled>&#9660;</button>'
                '<button class="tiny" data-base="a" aria-label="Base left" disabled>&#9664;</button>'
                '<button class="tiny" data-base="d" aria-label="Base right" disabled>&#9654;</button>'
                '</span></div>')
        parts.append('<div class="joints">')
        for n, name in enumerate(rows, 1):
            joint = limits[name]
            arm = name in model['arm']['joints']
            if arm and teleop:
                label = (f'<button class="jname" data-select="{n - 1}" '
                         f'aria-pressed="{str(n == 1).lower()}" disabled '
                         f'title="select it, as {n} does">'
                         f'<span class="key">{n}</span>{esc(name)}</button>')
            elif arm:
                label = f'<span class="jname">{esc(name)}</span>'
            else:
                key = ('<span class="key" title="[ opens, ] closes">[ ]</span>' if teleop else '')
                label = f'<span class="jname">{key}{esc(name)}</span>'
            down, up = ((f'{esc(name)} down', f'{esc(name)} up') if arm
                        else ('close the jaw', 'open the jaw'))
            jog = (lambda d, lbl, glyph: f'<button class="jog" data-jog="{d}" aria-label="{lbl}" '
                   f'disabled>{glyph}</button>' if teleop else '')
            parts.append(
                f'<div class="jrow" data-joint="{esc(name)}">'
                f'<div class="jhead">{label}<span class="deg">+0.0&deg;</span></div>'
                f'<div class="jctl">{jog(-1, down, "&minus;")}'
                f'<input type="range" aria-label="{esc(name)}" '
                f'min="{joint["lower"]}" max="{joint["upper"]}" step="0.001" value="0" disabled>'
                f'{jog(1, up, "+")}</div>'
                f'<div class="rng{"" if teleop else " flat"}">'
                f'{_deg(joint["lower"])} &hellip; {_deg(joint["upper"])}</div>'
                + ''.join(f'<div class="rng fit{"" if teleop else " flat"}" data-fitted="{esc(part_name)}">'
                          f'{esc(part_name)}: {_deg(stop[0])} &hellip; {_deg(stop[1])}</div>'
                          for part_name, part in fitted.items()
                          if (stop := part.get('stops', {}).get(name)))
                + '</div>')
        parts.append('</div>')
        parts.append('<div class="poses" aria-label="Named poses">')
        for name in model['poses']:
            parts.append(f'<button class="chip" data-pose="{esc(name)}" disabled>{esc(name)}</button>')
        parts.append('</div>')
        if teleop:
            parts.append('<p class="keys js-only"><kbd>1</kbd>&ndash;'
                         f'<kbd>{len(model["arm"]["joints"])}</kbd> joint &middot; '
                         '<kbd>,</kbd> <kbd>.</kbd> jog &middot; <kbd>[</kbd> <kbd>]</kbd> jaw '
                         '&middot; <kbd>-</kbd> <kbd>+</kbd> step &middot; <kbd>h</kbd> home'
                         + (' &middot; <kbd>f</kbd> frames' if 'frames' in have else '')
                         + '<br>the keys of <code>make drive</code></p>'
                         '<p class="sub js-only">The buttons do what the keys do: '
                         'hold one to repeat.</p>')
        speed = max(j.get('velocity', 0) for j in model['joints'])
        parts.append(f'<p class="sub">Limits from the description; speed capped at '
                     f'{speed:g} rad/s, the servo\'s datasheet derated. Poses from '
                     f'the profile.</p>')
        # The build-up page, from the Lab page only: a lesson has its own.
        if flow_href and not inline_mode:
            parts.append(f'<p class="sub">How a model produces one action, followed down to '
                         f'the servo bus: <a href="{esc(flow_href)}">From the model to the '
                         f'motor</a>.</p>')
        parts.append('</div></section>')
    if panes:
        labels = {'states': '/joint_states', 'tf': 'tf', 'bus': 'servo bus', 'dataset': 'dataset'}
        tabs = ''.join(f'<button data-pane="{p}" aria-pressed="{str(i == 0).lower()}">'
                       f'{labels[p]}</button>' for i, p in enumerate(panes))
        parts.append('<section class="panel" id="p-inspect" aria-labelledby="h-inspect" hidden>'
                     f'<header><{hx} id="h-inspect">Inspector</{hx}>'
                     '<button class="x" data-close="p-inspect" aria-label="Close">&times;</button>'
                     f'</header><div class="itabs" role="group" aria-label="View">{tabs}'
                     '</div><div class="body"><pre class="ipane" id="ipane"></pre>'
                     '<p class="sub" id="ipane-note"></p></div></section>')
    if real_camera:
        parts.append('<section class="panel" id="p-webcam" aria-labelledby="h-webcam" hidden>'
                     f'<header><{hx} id="h-webcam">Real camera</{hx}>'
                     '<button class="x" data-close="p-webcam" aria-label="Close">&times;</button>'
                     '</header><div class="body" id="webcam-body"><p class="sub">A real camera\'s '
                     'picture, in this page.</p></div></section>')
    if real_arm:
        parts.append('<section class="panel" id="p-arm" aria-labelledby="h-arm" hidden>'
                     f'<header><{hx} id="h-arm">Real arm</{hx}>'
                     '<button class="x" data-close="p-arm" aria-label="Close">&times;</button>'
                     '</header><div class="body" id="arm-body"><p class="sub">Connect a real '
                     f'{esc(robot['name'])} over USB, in Chrome or Edge on a computer.</p></div></section>')
        parts.append('<section class="panel" id="p-record" aria-labelledby="h-record" hidden>'
                     f'<header><{hx} id="h-record">Record</{hx}>'
                     '<button class="x" data-close="p-record" aria-label="Close">&times;</button>'
                     '</header><div class="body" id="record-body"><p class="sub">Record keeps the '
                     'sim\'s motion; with a real arm armed, it saves training episodes.</p></div></section>')
        parts.append('<section class="panel" id="p-leader" aria-labelledby="h-leader" hidden>'
                     f'<header><{hx} id="h-leader">Leader arm</{hx}>'
                     '<button class="x" data-close="p-leader" aria-label="Close">&times;</button>'
                     '</header><div class="body" id="leader-body"><p class="sub">Connect a leader '
                     'arm over USB, in Chrome or Edge on a computer: the sim copies it, and an armed '
                     'follower copies the sim.</p></div></section>')
        parts.append('<section class="panel" id="p-pad" aria-labelledby="h-pad" hidden>'
                     f'<header><{hx} id="h-pad">Controller</{hx}>'
                     '<button class="x" data-close="p-pad" aria-label="Close">&times;</button>'
                     '</header><div class="body" id="pad-body"><p class="sub">Plug in a game '
                     'controller, or pair it over Bluetooth, and press any button on it.</p>'
                     '</div></section>')
    if code_ids:
        parts.append('<section class="panel" id="p-code" aria-labelledby="h-code" hidden>'
                     f'<header><{hx} id="h-code">Code</{hx}>'
                     '<button class="x" data-close="p-code" aria-label="Close">&times;</button>'
                     '</header><div class="body" id="code-body"><p class="sub">The repository\'s '
                     'own code behind what you do here appears once you move the arm.</p>'
                     '</div></section>')
    parts.append('</div>')
    parts.append('</div>')
    return ''.join(parts)


def sim_block(lesson, scene, meta, model, esc, inline, render):
    """The simulation block for one lesson: its scene, inline, with its tasks."""
    features, caption = scene
    lab = lesson.get('lab') if isinstance(lesson.get('lab'), dict) else None
    intro = render(lab['brief']) if lab else f'<p>{inline(caption)}</p>' if caption else ''
    note = ('<p class="labnote">Kinematic: joints move at their real speed limit, but '
            'there is no gravity, no load and no physics.'
            + (' That is what the steps below are for.' if lesson.get('status') != 'planned'
               else '') + '</p>')
    return ('<h2>In the simulation</h2>'
            f'<div class="labintro">{intro}</div>{note}'
            + lab_body(meta, model, None, esc, inline, True, mode='inline',
                       scene=features, lesson=lesson))


def course_scene(view):
    """Every feature the course's scenes reach by its end, in FEATURES order."""
    have = set()
    for features, _ in scenes(view).values():
        have.update(features)
    return [n for n in FEATURES if n in have]


def stage_sim(stage, scene, meta, model, esc, inline, name):
    """
    One stage's finished scene: its caption, and the arm in it, free play.
    On the front page each stage's is one of these, swapped in by lab.js.
    """
    features, caption = scene
    # The caption is above the view already; About says what to do.
    about = ''
    if 'sort' in features:
        about += ('<p>Type a prompt, or take one of the examples, and press <b>Run</b>: a '
                  '<em>scripted</em> policy reads it, plans each pick and place with the arm\'s own '
                  'solver, and drives the arm through the same controllers your keys do. It is '
                  'geometry, not learning: a trained policy is a planned lesson. Or be the policy '
                  'yourself: drive the jaw down over a block, close it to pick the block up, and '
                  'open it over a tray.</p>')
    else:
        about += ('<p>Free play: nothing to tick off here. Click into the view to drive it, '
                  'drag to turn it.</p>')
    return (f'<div class="labintro"><p><b>{name(stage)}: {esc(stage["title"])}.</b> '
            f'{inline(caption)}</p></div>'
            '<p class="labnote">Kinematic: joints move at their real speed limit, but '
            'there is no gravity, no load and no physics.</p>'
            + lab_body(meta, model, None, esc, inline, True, mode='inline',
                       scene=features, about=about))


def front_block(view, meta, model, esc, inline, lab_href, lessons, name, stage_href='',
                compact=False):
    """
    The simulation on a front page, with a card per stage under it. A card
    swaps in that stage's finished scene (lab.js, from the <template>s
    here); the last stage's is shown first.

    `compact` is for the site's home page, where the block sits inside the
    course's card: no heading or introduction of its own, and each stage
    card is its number and title only (the caption shows over the view
    once the stage is picked).
    """
    robot = esc(meta['robot']['name'])
    path = [st for st in view if st.get('kind') != 'track']
    finished = stage_scenes(view)
    shown = path[-1]
    cards, templates = [], []
    for st in path:
        here = st is shown
        block = stage_sim(st, finished[st['id']], meta, model, esc, inline, name)
        templates.append(f'<template id="scene-{esc(st["id"])}">{block}</template>')
        cards.append(
            f'<li><button class="stage-card" data-stage="{esc(st["id"])}" '
            f'aria-pressed="{str(here).lower()}" aria-controls="stage-sim">'
            f'<span class="n">{st["number"]:02d}</span><b>{esc(st["title"])}</b>'
            + ('' if compact else f'<span>{inline(finished[st["id"]][1])}</span>')
            + '</button>'
            f'<a href="{stage_href}stage-{esc(st["id"])}.html">Open {name(st).lower()} &rarr;</a></li>')
    head = ('' if compact else
            f'<h2>Drive the {robot} in your browser</h2>'
            f'<p>The real arm\'s meshes, joints and limits, here on the page, as each stage '
            f'leaves it: pick a stage below. Nothing to install. '
            f'<a href="{lab_href}">The Lab page</a> has {lessons} lessons\' tasks, checked '
            f'as you go.</p>')
    cls = 'stage-cards compact' if compact else 'stage-cards'
    return (head + f'<div class="stage-sim" id="stage-sim">'
            + stage_sim(shown, finished[shown['id']], meta, model, esc, inline, name)
            + '</div>'
            + (f'<p class="pick">Select a stage to view the {robot} as it stands at the end of that stage.</p>'
               if compact else '')
            + f'<ol class="{cls}" aria-label="Show the arm as a stage leaves it">'
            + ''.join(cards) + '</ol>' + ''.join(templates))


def lesson_card(lesson, inline, render):
    """The 'try it in the lab' section on a lesson that has one."""
    lab = lesson['lab']
    items = ''.join(f'<li>{inline(t["do"])}</li>' for t in lab['tasks'])
    return (
        '<h2>Try it in the lab</h2>'
        '<div class="labcard">'
        '<div class="labcard-text">'
        f'{render(lab["brief"])}'
        f'<ol class="labtasks">{items}</ol>'
        f'<p><a class="labgo" href="lab.html?task={lesson["id"]}">Open the lab with '
        f'these {len(lab["tasks"])} tasks &rarr;</a></p>'
        '<p class="labnote">In your browser, nothing to install. The lab is '
        'kinematic: joints move at their real speed limit, but there is no '
        'gravity, no load and no physics. That is what the steps below are for.</p>'
        '</div></div>')


#: Styles for the lesson card and the course pages' lab links. These go
#: into every page's stylesheet, so they live beside build_site's STYLE.
CARD_STYLE = """
.labcard { position: relative; border: 1px solid color-mix(in srgb, var(--accent) 35%, var(--line));
           border-radius: 14px; padding: 4px 20px 6px; margin: 18px 0 8px;
           background:
             linear-gradient(var(--grid) 1px, transparent 1px) 0 0 / 22px 22px,
             linear-gradient(90deg, var(--grid) 1px, transparent 1px) 0 0 / 22px 22px,
             color-mix(in srgb, var(--accent) 5%, var(--panel)); }
.labcard::before { content: ""; position: absolute; left: 0; top: 14px; bottom: 14px; width: 3px;
                   border-radius: 0 3px 3px 0; background: var(--thread); }
.labtasks { margin: 6px 0 10px; padding-left: 22px; }
.labtasks li { margin: 3px 0; }
a.labgo { display: inline-block; font-weight: 650; text-decoration: none; padding: 7px 14px;
          border-radius: 999px; background: var(--accent); color: var(--bg); }
a.labgo:hover { filter: brightness(1.08); }
.labnote { color: var(--dim); font-size: 13.5px; }
.lab-callout { display: grid; grid-template-columns: minmax(0, 1fr) auto; gap: 6px 22px;
               align-items: center; border: 1px solid var(--line); border-radius: 14px;
               padding: 16px 20px; margin: 26px 0;
               background:
                 linear-gradient(var(--grid) 1px, transparent 1px) 0 0 / 22px 22px,
                 linear-gradient(90deg, var(--grid) 1px, transparent 1px) 0 0 / 22px 22px,
                 var(--panel); }
.lab-callout b { font: 600 19px/1.3 var(--serif); display: block; }
.lab-callout p { margin: 4px 0 0; color: var(--dim); font-size: 15px; }
@media (max-width: 640px) { .lab-callout { grid-template-columns: 1fr; } }
"""


def lab_callout(href, lessons, robot='SO-101'):
    """A short invitation to the lab, for the course's front pages."""
    return (f'<div class="lab-callout"><div><b>Drive the {robot} in your browser</b>'
            f'<p>The real arm\'s meshes, joints and limits, on the keys of '
            f'<code>make drive</code>. {lessons} lessons have tasks it checks '
            f'as you go. Nothing to install.</p></div>'
            f'<a class="labgo" href="{href}">Open the lab &rarr;</a></div>')


# ------------------------------------------------------------------ build

def build_lab(root, folder, view, meta, page, esc, inline, render, flow_href=''):
    """
    Write the lab into the course's folder: lab.html, and lab/ beside it.

    Returns (a one-line summary for the build log, the robot model or
    None when the lab could not be built). Without the fetched
    inputs the page is still written, saying how to get them, so a
    checkout that never ran the fetches builds a site that explains
    itself rather than one with a dead link in its header.
    """
    root = pathlib.Path(root)
    profile = load_profile(root)
    tasks = tasks_json(view, inline, render)
    missing = []
    model = None
    if profile is None:
        missing.append(str(profile_path(root).relative_to(root)))
    else:
        urdf = root / VENDOR / profile['description']['urdf']
        if not urdf.exists():
            missing.append(str(urdf.relative_to(root)))
        else:
            model = robot_model(root, profile)
            # Every mesh the description names, not only the description:
            # a fetch cut off part-way leaves the URDF and some of them.
            urdf_dir = urdf.parent
            for link in model['links'].values():
                for visual in link['visuals']:
                    source = mesh_path(urdf_dir, visual['file'])
                    if not source.exists():
                        missing.append(shown(source, root))
            for part in model['fitted'].values():
                if 'mesh' in part and not (root / part['file']).exists():
                    missing.append(part['file'])
    missing += [f'{THREE}/{name}' for name in THREE_FILES + (THREE_LICENSE,)
                if not (root / THREE / name).exists()]
    if not (root / APACHE_LICENSE).exists():
        missing.append(APACHE_LICENSE)
    missing = list(dict.fromkeys(missing))
    # How the profile says its description is fetched (the SO-101's: make
    # so101-fetch), for the messages below.
    fetch = ((profile or {}).get('description') or {}).get('fetch') or 'make so101-fetch'

    version = ''  # set once the lab's files are written; see below

    def write(body, built):
        (folder / 'lab.html').write_text(page(
            f'Lab · {meta["title"]}', body,
            body_class='lab' if built else 'lab lab-flow', extra_style=LAB_STYLE,
            module=(f'lab/lab.js?v={version}' if built else ''),
            head_extra=(NOSCRIPT_STYLE if built else '')))

    def refuse(why, summary):
        write(lab_body(meta, model, tasks, esc, inline, built=False, why=why,
                       flow_href=flow_href), False)
        return f'lab not built: {summary}'

    if missing:
        why = ('It needs ' + ', '.join(f'<code>{esc(m)}</code>' for m in missing)
               + f'. <code>{esc(fetch)}</code> fetches the arm again from the start.')
        return refuse(why, f'missing {", ".join(missing)}'), None

    model['teleop'] = {'jog_steps': jog_steps(root), 'speed': 1,
                       'jog_seconds': JOG_SECONDS, 'home_seconds': HOME_SECONDS}
    # Where each fitted part stops the arm: worked out from the geometry
    # here, once, so the page only narrows the joint. `make site` has
    # already compared it with where the real arm stopped (check_fitted).
    for part in model['fitted'].values():
        if 'mesh' in part:
            continue
        try:
            part['stops'] = part_stops(root, profile, part)
        except (ValueError, OSError, KeyError, struct.error):
            part['stops'] = {}
    lab = folder / 'lab'
    meshes = lab / 'meshes'
    meshes.mkdir(parents=True, exist_ok=True)
    urdf_dir = (root / VENDOR / profile['description']['urdf']).parent
    packed, before, after, triangles = {}, 0, 0, 0
    for link in model['links'].values():
        for visual in link['visuals']:
            name = visual.pop('mesh')
            source = mesh_path(urdf_dir, visual.pop('file'))
            visual['mesh'] = name
            if name in packed:
                continue
            data = source.read_bytes()
            try:
                blob, count = pack_stl(data)
            except (ValueError, struct.error) as error:
                shutil.rmtree(lab, ignore_errors=True)
                where = shown(source, root)
                return refuse(f'<code>{esc(where)}</code> is not a whole binary STL '
                              f'({esc(str(error))}). Run <code>{esc(fetch)}</code> '
                              f'to fetch the arm again.', f'{where}: {error}'), None
            (meshes / f'{name}.bin').write_bytes(blob)
            packed[name] = f'meshes/{name}.bin'
            before += len(data)
            after += len(blob)
            triangles += count
    # A fitted part that is a mesh (the wrist camera mount): packed as the
    # description's are, once its checksum is the profile's.
    for part in model['fitted'].values():
        if 'mesh' not in part:
            continue
        source = root / part.pop('file')
        data = source.read_bytes()
        if hashlib.sha256(data).hexdigest() != part.pop('sha256'):
            shutil.rmtree(lab, ignore_errors=True)
            return refuse(f'<code>{esc(shown(source, root))}</code> is not the file the profile '
                          f'names (its checksum differs). Run <code>{esc(fetch)}</code>.',
                          f'{shown(source, root)}: checksum'), None
        try:
            blob, count = pack_stl(data)
        except (ValueError, struct.error) as error:
            shutil.rmtree(lab, ignore_errors=True)
            return refuse(f'<code>{esc(shown(source, root))}</code> is not a whole STL '
                          f'({esc(str(error))}). Run <code>{esc(fetch)}</code>.',
                          f'{shown(source, root)}: {error}'), None
        (meshes / f'{part["mesh"]}.bin').write_bytes(blob)
        packed[part['mesh']] = f'meshes/{part["mesh"]}.bin'
        before += len(data)
        after += len(blob)
        triangles += count
    model['meshes'] = packed
    model['tasks'] = tasks
    model['code'] = code_json(root, load_traces(root))
    model['prompts'] = sort_prompts(view)
    lab_json = json.dumps(model, separators=(',', ':'))
    (lab / 'lab.json').write_text(lab_json)

    # One version for all of lab/, from what is in it. The server lets
    # browsers keep lab/ for a week (docker/Dockerfile.site), and the
    # names never change, so every URL into lab/ carries ?v=<this>: a
    # rebuild that changes anything changes every URL, and a reader
    # never gets new pages with last week's script.
    digest = hashlib.sha256()
    for blob in sorted((meshes / f'{name}.bin').read_bytes() for name in packed):
        digest.update(blob)
    # The commit is left out: it changes on every commit, and the version
    # should change only when what a browser downloads does.
    hashed = dict(model, code=dict(model['code'], commit='')) if model.get('code') else model
    digest.update(json.dumps(hashed, separators=(',', ':')).encode())
    digest.update((root / LAB_JS).read_bytes())
    digest.update((root / LAB_SERIAL).read_bytes())
    digest.update((root / LAB_BOARD).read_bytes())
    for name in THREE_FILES:
        digest.update((root / THREE / name).read_bytes())
    version = digest.hexdigest()[:10]
    model['version'] = version

    vendor = lab / 'three'
    vendor.mkdir(exist_ok=True)
    for name in THREE_FILES:
        text = (root / THREE / name).read_text()
        # An import map would let `from 'three'` resolve, but it is an
        # inline script, which the CSP refuses. So the specifier is made
        # relative instead; three.module.min.js sits beside them. It
        # carries the version too, or the addon would load a second copy.
        text = text.replace("from 'three';", f"from './three.module.min.js?v={version}';")
        (vendor / name).write_text(text)
    notice = root / THREE / 'NOTICE'
    if notice.exists():
        shutil.copy(notice, vendor / 'NOTICE')
    shutil.copy(root / THREE / THREE_LICENSE, vendor / 'LICENSE')
    # Apache-2.0, section 4: a copy of the licence, the upstream notice, and
    # a statement of what was changed, beside the changed files. The
    # upstream NOTICE says the files were fetched unmodified, which was
    # true of vendor/ and is not true here, so this one says both.
    so101_notice = urdf_dir / 'NOTICE'
    upstream = so101_notice.read_text().strip() if so101_notice.exists() else ''
    (meshes / 'NOTICE').write_text(
        f'{model["name"]} meshes, as served by the 3VN Robotics course lab\n\n'
        'The upstream notice, as fetched into vendor/:\n\n'
        + '\n'.join('    ' + line for line in upstream.splitlines()) + '\n\n'
        'Changed by 3VN for this directory: each STL that the URDF names was\n'
        'converted by lab/build_lab.py into the .bin format beside this file.\n'
        'Vertices are de-duplicated and indexed, and positions are quantised to\n'
        '16 bits across each part\'s own bounding box, a few micrometres on the\n'
        'largest part. No geometry is added or removed beyond that rounding. The\n'
        'URDF is not served; the joints and origins the lab uses are in\n'
        '../lab.json. The Apache License 2.0 is in LICENSE beside this file.\n')
    shutil.copy(root / APACHE_LICENSE, meshes / 'LICENSE')
    shutil.copy(root / LAB_JS, lab / 'lab.js')
    shutil.copy(root / LAB_SERIAL, lab / 'serial.js')
    shutil.copy(root / LAB_CAPTURE, lab / 'capture.js')
    shutil.copy(root / LAB_BOARD, lab / 'board.js')

    write(lab_body(meta, model, tasks, esc, inline, built=True, flow_href=flow_href), True)
    return (f'lab: {len(packed)} meshes, {triangles:,} triangles, '
            f'{before / 1e6:.1f} MB of STL packed to {after / 1e6:.1f} MB; '
            f'{len(tasks)} lessons with tasks'), model
