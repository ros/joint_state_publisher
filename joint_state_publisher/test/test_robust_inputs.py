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
import std_msgs.msg

URDF = """<?xml version="1.0"?>
<robot name="two_joint_robot">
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
        return jsp

    yield make
    for jsp in nodes:
        jsp.destroy_node()
    rclpy.try_shutdown()


def test_invalid_description_on_topic_is_ignored(make_jsp):
    jsp = make_jsp()
    jsp.robot_description_cb(std_msgs.msg.String(data='<robot name="r"><joint/></robot>'))
    assert set(jsp.free_joints) == {'j1', 'j2'}


def test_source_message_with_fewer_values_than_names(make_jsp):
    jsp = make_jsp()
    msg = sensor_msgs.msg.JointState(name=['j1', 'j2'], position=[0.2], velocity=[0.5])
    jsp.source_cb(msg)
    assert jsp.free_joints['j1']['position'] == pytest.approx(0.2)
    assert jsp.free_joints['j1']['velocity'] == pytest.approx(0.5)
    assert jsp.free_joints['j2']['position'] == 0.0
    assert 'velocity' not in jsp.free_joints['j2']


@pytest.mark.parametrize('rate', ['0', '-5'])
def test_rate_must_be_positive(make_jsp, rate):
    with pytest.raises(Exception, match='"rate" must be greater than 0'):
        make_jsp(f'rate:={rate}')
