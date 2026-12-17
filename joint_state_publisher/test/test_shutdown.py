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

import os
import signal
import subprocess
import sys
import time

import pytest


# Under ros2 launch, Ctrl+C sends SIGINT from the terminal and then again from launch.
@pytest.mark.parametrize('signals', [
    [signal.SIGINT], [signal.SIGTERM], [signal.SIGINT, signal.SIGINT]])
def test_clean_exit_on_signal(signals):
    urdf = os.path.join(os.path.dirname(__file__), 'multi_joint_robot.urdf')
    proc = subprocess.Popen(
        [sys.executable, '-m', 'joint_state_publisher.joint_state_publisher', urdf],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        time.sleep(2.0)
        assert proc.poll() is None, proc.communicate()
        for sig in signals:
            proc.send_signal(sig)
            time.sleep(0.01)
        _, stderr = proc.communicate(timeout=10)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
    assert 'Traceback' not in stderr, stderr
    assert proc.returncode == 0
