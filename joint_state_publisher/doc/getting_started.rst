Getting started
===============

``joint_state_publisher`` reads a robot description and publishes a
``sensor_msgs/msg/JointState`` message with a value for every movable joint of the robot.
Together with ``robot_state_publisher``, it gives a complete set of transforms for a robot,
even when nothing is reading the real joint positions: for example, to look at a model in RViz.

.. image:: images/data_flow.png
   :alt: The robot description, source topics and parameters go into joint_state_publisher,
         which publishes joint_states for robot_state_publisher.

The node:

1. Reads the robot description, either from a file given on the command line or from the
   ``robot_description`` topic.
2. Finds the joints that can move, and gives each one a starting value.
3. Every ``1 / rate`` seconds, publishes the current value of every joint on ``joint_states``.

A graphical version with a slider per joint is in the ``joint_state_publisher_gui`` package.

A robot to work with
--------------------

The examples in this documentation use this small pan-tilt unit with a two-finger gripper.
Save it as ``pan_tilt.urdf``:

.. code-block:: xml

   <?xml version="1.0"?>
   <robot name="pan_tilt">
     <link name="base_link"/>
     <link name="pan_link"/>
     <link name="tilt_link"/>
     <link name="camera_link"/>
     <link name="left_finger"/>
     <link name="right_finger"/>

     <!-- Turns forever, published between -pi and pi. -->
     <joint name="pan_joint" type="continuous">
       <parent link="base_link"/>
       <child link="pan_link"/>
       <origin xyz="0 0 0.1"/>
       <axis xyz="0 0 1"/>
     </joint>

     <!-- Limited joint, narrowed by its safety controller. -->
     <joint name="tilt_joint" type="revolute">
       <parent link="pan_link"/>
       <child link="tilt_link"/>
       <origin xyz="0 0 0.05"/>
       <axis xyz="0 1 0"/>
       <limit lower="-1.5" upper="1.5" effort="1.0" velocity="1.0"/>
       <safety_controller soft_lower_limit="-1.0" soft_upper_limit="1.0"
                          k_position="10" k_velocity="1"/>
     </joint>

     <!-- Never published, fixed joints have no state. -->
     <joint name="camera_joint" type="fixed">
       <parent link="tilt_link"/>
       <child link="camera_link"/>
       <origin xyz="0.05 0 0"/>
     </joint>

     <!-- Zero is outside the limits, so it starts in the middle. -->
     <joint name="left_finger_joint" type="prismatic">
       <parent link="tilt_link"/>
       <child link="left_finger"/>
       <axis xyz="0 1 0"/>
       <limit lower="0.01" upper="0.05" effort="1.0" velocity="0.1"/>
     </joint>

     <!-- Follows left_finger_joint in the opposite direction. -->
     <joint name="right_finger_joint" type="prismatic">
       <parent link="tilt_link"/>
       <child link="right_finger"/>
       <axis xyz="0 1 0"/>
       <limit lower="-0.05" upper="-0.01" effort="1.0" velocity="0.1"/>
       <mimic joint="left_finger_joint" multiplier="-1"/>
     </joint>
   </robot>

.. note::

   The URDF is passed below as a parameter value on the command line, and parameter values
   given that way are read as YAML.
   A colon followed by a space anywhere in the file, even inside a comment, makes it a YAML
   mapping and ``robot_state_publisher`` fails with ``Couldn't parse parameter override rule``.
   Launch files don't have this problem when the value is marked as a string (see below).

Publishing joint states
-----------------------

Run each command in its own terminal, from the directory that has ``pan_tilt.urdf``.

Terminal 1, ``robot_state_publisher`` publishes the description on the ``robot_description``
topic and turns joint states into transforms:

.. code-block:: console

   $ ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(cat pan_tilt.urdf)"
   [INFO] [robot_state_publisher]: Robot initialized

Terminal 2, ``joint_state_publisher`` waits for the description on the topic, then starts
publishing:

.. code-block:: console

   $ ros2 run joint_state_publisher joint_state_publisher
   [INFO] [joint_state_publisher]: Waiting for robot_description to be published on the robot_description topic...
   [INFO] [joint_state_publisher]: Got description, configuring robot

Terminal 3, look at what it publishes:

.. code-block:: console

   $ ros2 topic echo --once /joint_states
   header:
     stamp:
       sec: 1797461730
       nanosec: 476372170
     frame_id: ''
   name:
   - pan_joint
   - tilt_joint
   - left_finger_joint
   - right_finger_joint
   position:
   - 0.0
   - 0.0
   - 0.030000000000000002
   - -0.030000000000000002
   velocity: []
   effort: []
   ---

- ``camera_joint`` is not there, because a fixed joint has no state.
- ``left_finger_joint`` starts at 0.03, the middle of its limits, because 0 is outside them.
- ``right_finger_joint`` mimics ``left_finger_joint`` with a multiplier of -1.
- Only positions are published; velocities and efforts are empty by default.

The message is published 10 times per second, the default ``rate``:

.. code-block:: console

   $ ros2 topic hz /joint_states
   average rate: 10.000
   	min: 0.097s max: 0.103s std dev: 0.00143s window: 9

With the joint states, ``robot_state_publisher`` can now publish every transform, including
the ones below the movable joints:

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo base_link camera_link
   At time 1797461734.676372590
   - Translation: [0.050, 0.000, 0.150]
   - Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]

Press Ctrl+C in each terminal to stop the nodes.

Giving the description as a file
--------------------------------

Instead of waiting for the topic, the node can read the description from a file given as its
only argument.
It then starts publishing straight away, without ``robot_state_publisher``:

.. code-block:: console

   $ ros2 run joint_state_publisher joint_state_publisher pan_tilt.urdf
   [INFO] [joint_state_publisher]: Got description, configuring robot

The file can be a URDF, an SDF or a COLLADA file (see :doc:`tutorials`).
The node still subscribes to ``robot_description``: a description published there later
replaces the one from the file.

Using a launch file
-------------------

A launch file usually starts both nodes together.
This one loads the parameters of ``joint_state_publisher`` from a file, ``jsp_params.yaml``:

.. code-block:: yaml

   joint_state_publisher:
     ros__parameters:
       rate: 20
       source_list: ['/encoders']
       zeros:
         pan_joint: 1.57
         tilt_joint: 0.5

``display.launch.py``:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import DeclareLaunchArgument
   from launch.substitutions import Command, LaunchConfiguration
   from launch_ros.actions import Node
   from launch_ros.parameter_descriptions import ParameterValue


   def generate_launch_description():
       robot_description = ParameterValue(
           Command(['xacro ', LaunchConfiguration('model')]), value_type=str)
       return LaunchDescription([
           DeclareLaunchArgument('model', default_value='pan_tilt.urdf'),
           Node(
               package='robot_state_publisher',
               executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description}]),
           Node(
               package='joint_state_publisher',
               executable='joint_state_publisher',
               parameters=['jsp_params.yaml']),
       ])

``display.launch.xml``:

.. code-block:: xml

   <launch>
     <arg name="model" default="pan_tilt.urdf"/>
     <node pkg="robot_state_publisher" exec="robot_state_publisher">
       <param name="robot_description" value="$(command 'xacro $(var model)')" type="str"/>
     </node>
     <node pkg="joint_state_publisher" exec="joint_state_publisher">
       <param from="jsp_params.yaml"/>
     </node>
   </launch>

``display.launch.yaml``:

.. code-block:: yaml

   launch:
   - arg:
       name: model
       default: pan_tilt.urdf
   - node:
       pkg: robot_state_publisher
       exec: robot_state_publisher
       param:
       - name: robot_description
         value: $(command 'xacro $(var model)')
         type: str
   - node:
       pkg: joint_state_publisher
       exec: joint_state_publisher
       param:
       - from: jsp_params.yaml

``xacro`` also accepts plain URDF files, so the same launch file works for both.
Marking the description as a string (``value_type=str`` or ``type="str"``) keeps it from being
read as YAML.

Start any of them with ``ros2 launch``, then check the result in another terminal:

.. code-block:: console

   $ ros2 launch display.launch.py

.. code-block:: console

   $ ros2 topic echo --once --field position /joint_states
   array('d', [1.57, 0.5, 0.030000000000000002, -0.030000000000000002])
   ---
   $ ros2 topic hz /joint_states
   average rate: 19.998
   	min: 0.049s max: 0.050s std dev: 0.00016s window: 19

Where to go next
----------------

- :doc:`tutorials` covers every parameter: starting values, mimic joints, joint limits,
  moving joints automatically, merging joint states from other topics, and more.
- :doc:`reference` lists the topics, parameters and the rules used to choose each joint value.
- ``joint_state_publisher_gui`` adds a window with a slider for each joint.
