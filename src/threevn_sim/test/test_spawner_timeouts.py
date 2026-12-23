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
How long the simulator's spawners wait for a controller to switch on.

Two waits have to agree. The controller_manager may take --switch-timeout
over the switch; the spawner waits --service-call-timeout for its answer,
then asks again, up to three times. With the second one shorter, a slow
switch is asked for twice, and the second request is refused because the
controller is already on: "Failed to activate controller" about a
controller that works (seen on a busy Mac, 2026-12-22).

Read from the launch files as text, so this needs no simulator.
"""

import ast
import pathlib

from ament_index_python.packages import get_package_share_directory
import pytest

LAUNCH = pathlib.Path(get_package_share_directory('threevn_sim')) / 'launch'


def _spawners():
    """Return (launch file, the arguments of a spawner in it), for each."""
    found = []
    for path in sorted(LAUNCH.glob('*.launch.py')):
        for node in ast.walk(ast.parse(path.read_text())):
            if isinstance(node, ast.List):
                arguments = [getattr(item, 'value', None) for item in node.elts]
                if '--controller-manager' in arguments:
                    found.append((path.name, arguments))
    return found


def test_every_simulator_launch_file_is_looked_at():
    """The three that start a simulator each spawn their controllers."""
    assert [name for name, _ in _spawners()] == [
        'base_sim.launch.py', 'mm_sim.launch.py', 'sim.launch.py']


@pytest.mark.parametrize('name, arguments', _spawners())
def test_a_spawner_waits_as_long_as_the_switch_may_take(name, arguments):
    """A shorter wait asks twice, and reports a working controller as failed."""
    def seconds(option):
        assert option in arguments, f'{name}: its spawner has no {option}'
        return float(arguments[arguments.index(option) + 1])
    assert seconds('--service-call-timeout') >= seconds('--switch-timeout')
