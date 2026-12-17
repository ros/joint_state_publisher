# Copyright 2026 Open Source Robotics Foundation, Inc.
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

"""Check that the GUI closes and exits with 0 on SIGINT and SIGTERM."""

import os
import signal
import subprocess
import sys
import time

import pytest

URDF = os.path.join(os.path.dirname(__file__), '..', 'doc', 'examples', 'demo_arm.urdf')


def start_gui():
    env = dict(os.environ, QT_QPA_PLATFORM='offscreen', PYTHONUNBUFFERED='1')
    env.pop('WAYLAND_DISPLAY', None)
    proc = subprocess.Popen(
        [sys.executable, '-m', 'joint_state_publisher_gui.joint_state_publisher_gui', URDF],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
    # Wait until the sliders are built: the GUI logs "Centering" when it creates them.
    deadline = time.monotonic() + 20
    lines = []
    while time.monotonic() < deadline:
        line = proc.stdout.readline()
        lines.append(line)
        if 'Centering' in line or not line:
            break
    assert any('Centering' in line for line in lines), ''.join(lines)
    time.sleep(0.5)
    return proc


def stop(proc, signals):
    for sig in signals:
        proc.send_signal(sig)
        time.sleep(0.05)
    try:
        output, _ = proc.communicate(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
        output, _ = proc.communicate()
        pytest.fail('the GUI did not exit:\n' + output)
    return output


@pytest.mark.parametrize('signals', [
    [signal.SIGINT],
    [signal.SIGTERM],
    [signal.SIGINT, signal.SIGINT],  # as with Ctrl+C under ros2 launch
], ids=['sigint', 'sigterm', 'double_sigint'])
def test_gui_exits_cleanly(signals):
    proc = start_gui()
    output = stop(proc, signals)
    assert proc.returncode == 0, output
    assert 'Traceback' not in output, output
