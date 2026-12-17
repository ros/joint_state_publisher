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

"""Check that the sliders and text boxes show and set exact joint positions."""

import os

# Never open a window: draw off screen.
os.environ['QT_QPA_PLATFORM'] = 'offscreen'

from joint_state_publisher.joint_state_publisher import JointStatePublisher  # noqa: E402
from joint_state_publisher_gui.joint_state_publisher_gui import (  # noqa: E402
    JointStatePublisherGui, RANGE)
import pytest  # noqa: E402
from python_qt_binding.QtWidgets import QApplication  # noqa: E402
import rclpy  # noqa: E402

URDF = os.path.join(os.path.dirname(__file__), '..', 'doc', 'examples', 'demo_arm.urdf')


@pytest.fixture(scope='module')
def app():
    return QApplication.instance() or QApplication([])


@pytest.fixture
def make_gui(app):
    created = []

    def make(*ros_args):
        rclpy.init(args=['--ros-args', *ros_args] if ros_args else None)
        jsp = JointStatePublisher(URDF)
        gui = JointStatePublisherGui('test', jsp)
        created.append((gui, jsp))
        return gui

    yield make
    for gui, jsp in created:
        gui.close()
        jsp.destroy_node()
    rclpy.try_shutdown()


def test_text_boxes_show_starting_positions(make_gui):
    gui = make_gui()
    # elbow is limited to 0.5..2.5, so it starts at 1.5, the middle of its slider.
    assert gui.joint_map['elbow']['joint']['position'] == 1.5
    assert gui.joint_map['elbow']['display'].text() == '1.500'
    assert gui.joint_map['shoulder']['display'].text() == '0.000'
    assert gui.joint_map['elbow']['slider'].value() == RANGE // 2


def test_zeros_and_center_set_exact_positions(make_gui):
    gui = make_gui('-p', 'zeros.shoulder:=0.5', '-p', 'zeros.wrist_roll:=-1.0')
    shoulder = gui.joint_map['shoulder']
    assert shoulder['joint']['position'] == 0.5
    assert gui.joint_map['wrist_roll']['joint']['position'] == -1.0
    assert shoulder['display'].text() == '0.500'

    shoulder['slider'].setValue(0)  # drag to the lower limit
    assert shoulder['joint']['position'] == pytest.approx(-1.57)
    gui.centerEvent(None)
    assert shoulder['joint']['position'] == 0.5
    assert shoulder['display'].text() == '0.500'


def test_source_values_are_not_rounded(make_gui):
    gui = make_gui()
    elbow = gui.joint_map['elbow']
    elbow['joint']['position'] = 1.234567
    gui.updateSliders()
    assert elbow['joint']['position'] == 1.234567
    assert elbow['display'].text() == '1.235'


def test_randomize_stays_within_limits(make_gui):
    gui = make_gui()
    gui.randomizeEvent(None)
    for joint_info in gui.joint_map.values():
        joint = joint_info['joint']
        assert joint['min'] <= joint['position'] <= joint['max']
        assert joint_info['display'].text() == f"{joint['position']:.3f}"
