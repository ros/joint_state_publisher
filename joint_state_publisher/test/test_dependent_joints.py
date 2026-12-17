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

URDF = """<?xml version="1.0"?>
<robot name="dependent_joints_robot">
  <link name="l1"/>
  <link name="l2"/>
  <link name="l3"/>
  <link name="l4"/>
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
  <joint name="j3" type="revolute">
    <parent link="l3"/>
    <child link="l4"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/>
    <mimic joint="j1" multiplier="-1"/>
  </joint>
</robot>
"""


def publish_once(params, tmpdir):
    urdf_filename = tmpdir / 'robot.urdf'
    urdf_filename.write_text(URDF, encoding='utf-8')
    args = ['--ros-args']
    for param in params:
        args += ['-p', param]
    rclpy.init(args=args)
    try:
        jsp = joint_state_publisher.joint_state_publisher.JointStatePublisher(urdf_filename)
        published = []
        jsp.pub.publish = published.append
        jsp.timer_callback()
        jsp.destroy_node()
        return jsp, dict(zip(published[0].name, published[0].position))
    finally:
        rclpy.try_shutdown()


def test_dependent_joints_parameter(tmpdir):
    jsp, positions = publish_once([
        'zeros.j1:=0.3',
        'dependent_joints.j2.parent:=j1',
        'dependent_joints.j2.factor:=2.0',
        'dependent_joints.j2.offset:=0.1',
    ], tmpdir)
    assert 'j2' not in jsp.free_joints
    assert positions['j1'] == pytest.approx(0.3)
    assert positions['j2'] == pytest.approx(0.7)
    assert positions['j3'] == pytest.approx(-0.3)


def test_dependent_joints_parameter_overrides_mimic_tag(tmpdir):
    _, positions = publish_once([
        'zeros.j2:=0.4',
        'dependent_joints.j3.parent:=j2',
    ], tmpdir)
    assert positions['j3'] == pytest.approx(0.4)


def test_dependent_joints_unknown_parent(tmpdir):
    with pytest.raises(Exception, match='Parent "nope" of dependent joint "j2"'):
        publish_once(['dependent_joints.j2.parent:=nope'], tmpdir)
