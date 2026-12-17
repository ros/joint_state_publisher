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

import joint_state_publisher.joint_state_publisher
import pytest
import rclpy
import sensor_msgs.msg

URDF = """<?xml version="1.0"?>
<robot name="mimic_robot">
  <link name="l1"/>
  <link name="l2"/>
  <link name="l3"/>
  <joint name="j1" type="revolute">
    <parent link="l1"/>
    <child link="l2"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
  <joint name="j2" type="revolute">
    <parent link="l2"/>
    <child link="l3"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/>
    <mimic joint="j1" multiplier="-1"/>
  </joint>
</robot>
"""


@pytest.fixture
def make_jsp(tmpdir):
    urdf_filename = tmpdir / 'robot.urdf'
    urdf_filename.write_text(URDF, encoding='utf-8')
    nodes = []

    def make(*params):
        args = ['--ros-args']
        for param in params:
            args += ['-p', param]
        rclpy.init(args=args)
        jsp = joint_state_publisher.joint_state_publisher.JointStatePublisher(urdf_filename)
        nodes.append(jsp)
        published = []
        jsp.pub.publish = published.append
        return jsp, published

    yield make
    for jsp in nodes:
        jsp.destroy_node()
    rclpy.try_shutdown()


def test_no_default_positions_with_mimic_joints(make_jsp):
    jsp, published = make_jsp(
        'publish_default_positions:=false', 'publish_default_velocities:=true')
    jsp.timer_callback()
    assert list(published[0].name) == ['j1', 'j2']
    assert len(published[0].position) == 0
    assert len(published[0].velocity) == 2


def test_delta_without_default_positions(make_jsp):
    jsp, published = make_jsp('publish_default_positions:=false', 'delta:=0.1')
    jsp.timer_callback()
    assert len(published[0].position) == 0

    # Once a source gives a position, delta moves it, and the mimic joint follows.
    jsp.source_cb(sensor_msgs.msg.JointState(name=['j1'], position=[0.5]))
    jsp.timer_callback()
    assert list(published[1].position) == pytest.approx([0.6, -0.6])
