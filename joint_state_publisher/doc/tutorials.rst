Tutorials
=========

These tutorials use the ``pan_tilt.urdf`` robot from :doc:`getting_started`.
To keep the commands short, the description is given as a file, so only one node is needed.
Run the node in one terminal and the ``ros2`` commands that check it in another.

``--flow-style`` prints each message on one line; ``--field position`` prints only the
positions.

.. contents:: Sections
   :local:
   :depth: 1

Which joints are published
--------------------------

The node publishes one entry for every joint that can move, in the order they appear in the
file.

- URDF: ``revolute``, ``continuous`` and ``prismatic`` joints are published;
  ``fixed``, ``floating`` and ``planar`` joints are not.
- SDF: ``revolute``, ``continuous`` and ``prismatic`` joints are published;
  ``fixed``, ``ball``, ``gearbox``, ``revolute2``, ``screw`` and ``universal`` joints are not.
- COLLADA: only revolute joints whose lower and upper limits differ are published.

Every published joint needs limits, except continuous joints, which use -pi to pi.
A joint without them stops the node when the description comes from a file.
``nolimit.urdf`` is ``pan_tilt.urdf`` without the ``<limit>`` tag of ``tilt_joint``:

.. code-block:: console

   $ ros2 run joint_state_publisher joint_state_publisher nolimit.urdf
   ...
   Exception: Limits must be specified for joint "tilt_joint" of type "revolute"

When the same description arrives on the ``robot_description`` topic, the node logs a warning,
keeps the description it had (if any) and keeps running:

.. code-block:: console

   [INFO] [joint_state_publisher]: Got description, configuring robot
   [WARN] [joint_state_publisher]: Limits must be specified for joint "tilt_joint" of type "revolute"

Each joint starts at:

1. its value in the ``zeros`` parameter, if there is one;
2. otherwise 0, if 0 is within its limits;
3. otherwise the middle of its limits, ``(lower + upper) / 2``.

That is why ``left_finger_joint``, with limits 0.01 to 0.05, starts at 0.03.

Setting starting values
-----------------------

``zeros`` is a map from joint name to starting value.
On the command line, each joint is a separate parameter, ``zeros.<joint name>``:

.. code-block:: console

   $ ros2 run joint_state_publisher joint_state_publisher pan_tilt.urdf --ros-args -p zeros.tilt_joint:=0.5 -p zeros.left_finger_joint:=0.04

.. code-block:: console

   $ ros2 topic echo --once --flow-style --field position /joint_states
   array('d', [0.0, 0.5, 0.04, -0.04])
   ---

In a parameter file, it is a nested map.
This is the ``zeros`` part of the ``jsp_params.yaml`` file from :doc:`getting_started`:

.. code-block:: yaml

   joint_state_publisher:
     ros__parameters:
       zeros:
         pan_joint: 1.57
         tilt_joint: 0.5

.. code-block:: console

   $ ros2 run joint_state_publisher joint_state_publisher pan_tilt.urdf --ros-args --params-file jsp_params.yaml

.. code-block:: console

   $ ros2 topic echo --once --flow-style --field position /joint_states
   array('d', [1.57, 0.5, 0.030000000000000002, -0.030000000000000002])
   ---

The value is used as given, even if it is outside the joint limits.
A value for a mimic joint is ignored, because a mimic joint always follows its parent.

Mimic joints
------------

A joint with a ``<mimic>`` tag is not set on its own.
Its value is computed from the joint it mimics:

.. code-block:: text

   position = parent position * multiplier + offset
   velocity = parent velocity * multiplier

``multiplier`` defaults to 1 and ``offset`` to 0.
In ``pan_tilt.urdf``, ``right_finger_joint`` mimics ``left_finger_joint`` with a multiplier of
-1, so it is always the opposite of the left finger.

A joint can mimic a joint that is a mimic itself; the multipliers and offsets are combined
along the chain.
A chain that loops back on itself stops the node:

.. code-block:: console

   $ ros2 run joint_state_publisher joint_state_publisher mimic_cycle.urdf
   [INFO] [joint_state_publisher]: Got description, configuring robot
   [ERROR] [joint_state_publisher]: Found an infinite recursive mimic chain: ['j12', 'j34', 'j23', 'j12']

Set ``use_mimic_tags`` to ``false`` to ignore the ``<mimic>`` tags.
The joints are then independent, and start like any other joint:

.. code-block:: console

   $ ros2 run joint_state_publisher joint_state_publisher pan_tilt.urdf --ros-args -p use_mimic_tags:=false -p zeros.right_finger_joint:=-0.02

.. code-block:: console

   $ ros2 topic echo --once --flow-style --field position /joint_states
   array('d', [0.0, 0.0, 0.030000000000000002, -0.02])
   ---

.. note::

   The node also declares a ``dependent_joints`` parameter, meant to make a joint follow
   another one without changing the URDF
   (``dependent_joints.<joint>.parent``, ``.factor`` and ``.offset``).
   In this version the parameter is read but has no effect: the joint keeps its own value.
   Use a ``<mimic>`` tag in the description instead.

Joint limits and the safety controller
--------------------------------------

The limits of a joint come from its ``<limit>`` tag.
If the joint also has a ``<safety_controller>`` tag, its ``soft_lower_limit`` and
``soft_upper_limit`` narrow the range, when they are inside the hard limits.
Set ``use_smallest_joint_limits`` to ``false`` to always use the ``<limit>`` values.

The limits are only used to choose the starting value, to bound the motion of ``delta``
(next section), and by ``joint_state_publisher_gui`` for its sliders.
Values from ``zeros`` or from ``source_list`` topics are published as they are.

In ``pan_tilt.urdf``, ``tilt_joint`` has limits of -1.5 to 1.5 and a safety controller of
-1.0 to 1.0.
With ``delta``, it moves between -1.0 and 1.0; with ``use_smallest_joint_limits:=false`` it
moves between -1.5 and 1.5.

Moving joints automatically
---------------------------

``delta`` moves every free joint by that amount each time the node publishes, so the joints
move at ``delta * rate`` units per second.
This is a quick way to see that a model moves as expected, without a GUI.

- A joint with limits goes up to its upper limit, then back down to its lower limit, and so on.
- A continuous joint goes up to pi, then jumps to -pi and keeps going.
- Mimic joints follow their parent.

.. code-block:: console

   $ ros2 run joint_state_publisher joint_state_publisher pan_tilt.urdf --ros-args -p delta:=0.25

.. code-block:: console

   $ ros2 topic echo --flow-style --field position /joint_states
   array('d', [-3.141592653589793, -1.0, 0.05, -0.05])
   ---
   array('d', [-2.891592653589793, -1.0, 0.01, -0.01])
   ---
   array('d', [-2.641592653589793, -0.75, 0.05, -0.05])
   ---
   array('d', [-2.391592653589793, -0.5, 0.01, -0.01])
   ---
   array('d', [-2.141592653589793, -0.25, 0.05, -0.05])
   ---
   ...

``pan_joint`` has just wrapped from pi to -pi, ``tilt_joint`` turns back at -1.0, its safety
limit, and the fingers move between their limits on every step, because 0.25 is larger than
their whole range.

``delta`` needs the default positions; don't combine it with
``publish_default_positions:=false``.

Merging joint states from other topics
--------------------------------------

On a real robot, some joints may have sensors and others not.
``source_list`` is a list of topics of type ``sensor_msgs/msg/JointState``; the node subscribes
to each one and uses the values it receives instead of its own:

.. code-block:: console

   $ ros2 run joint_state_publisher joint_state_publisher pan_tilt.urdf --ros-args -p source_list:=['/encoders']

In another terminal, publish values for two joints and for a joint the robot doesn't have:

.. code-block:: console

   $ ros2 topic pub --once /encoders sensor_msgs/msg/JointState "{name: [tilt_joint, left_finger_joint, unknown_joint], position: [0.7, 0.045, 9.0]}"
   publisher: beginning loop
   publishing #1: sensor_msgs.msg.JointState(header=std_msgs.msg.Header(stamp=builtin_interfaces.msg.Time(sec=0, nanosec=0), frame_id=''), name=['tilt_joint', 'left_finger_joint', 'unknown_joint'], position=[0.7, 0.045, 9.0], velocity=[], effort=[])

   $ ros2 topic echo --once --flow-style /joint_states
   {header: {stamp: {sec: 1797461797, nanosec: 569700662}, frame_id: ''}, name: [pan_joint, tilt_joint, left_finger_joint, right_finger_joint], position: [0.0, 0.7, 0.045, -0.045], velocity: [], effort: []}
   ---

- ``tilt_joint`` and ``left_finger_joint`` take the received values, and the mimic joint
  follows.
- ``unknown_joint`` is ignored, and so are mimic joints in a source message.
- The values stay until another message changes them.

A message can carry only some fields.
Here, only a velocity for ``pan_joint``:

.. code-block:: console

   $ ros2 topic pub --once /encoders sensor_msgs/msg/JointState "{name: [pan_joint], velocity: [1.5]}"
   publisher: beginning loop
   publishing #1: sensor_msgs.msg.JointState(header=std_msgs.msg.Header(stamp=builtin_interfaces.msg.Time(sec=0, nanosec=0), frame_id=''), name=['pan_joint'], position=[], velocity=[1.5], effort=[])

   $ ros2 topic echo --once --flow-style /joint_states
   {header: {stamp: {sec: 1797461799, nanosec: 569749609}, frame_id: ''}, name: [pan_joint, tilt_joint, left_finger_joint, right_finger_joint], position: [0.0, 0.7, 0.045, -0.045], velocity: [1.5, 0.0, 0.0, 0.0], effort: []}
   ---

Once any joint has a velocity, the message has a velocity for every joint; the others are 0.

Each array in a source message should have one entry per name, or be empty.
If an array is shorter, the node uses the values that are there, leaves the other joints as they
were, and logs a warning (at most every 5 seconds):

.. code-block:: console

   $ ros2 topic pub --once /encoders sensor_msgs/msg/JointState "{name: [pan_joint, tilt_joint], position: [0.2]}"

.. code-block:: console

   [WARN] [joint_state_publisher]: Received a JointState with 2 names but 1 positions, 0 velocities and 0 efforts

Don't add the node's own ``joint_states`` topic to ``source_list``: it would only read its
own messages back.

Publishing velocities and efforts
---------------------------------

By default only positions are published.
``publish_default_velocities`` and ``publish_default_efforts`` add a velocity and an effort of
0 for every joint; ``publish_default_positions`` can turn the positions off:

.. code-block:: console

   $ ros2 run joint_state_publisher joint_state_publisher pan_tilt.urdf --ros-args -p publish_default_positions:=false -p publish_default_velocities:=true -p publish_default_efforts:=true

.. code-block:: console

   $ ros2 topic echo --once --flow-style /joint_states
   {header: {stamp: {sec: 1797461803, nanosec: 674442915}, frame_id: ''}, name: [pan_joint, tilt_joint, left_finger_joint, right_finger_joint], position: [0.0, 0.0, 0.0, 0.0], velocity: [0.0, 0.0, 0.0, -0.0], effort: [0.0, 0.0, 0.0, 0.0]}
   ---

The positions are still there, all 0, because ``pan_tilt.urdf`` has a mimic joint: a robot
with mimic joints always gets a position array.
Without mimic joints, ``position`` is empty.

Values received on ``source_list`` topics are published whatever these parameters say.

Publishing rate
---------------

``rate`` is the number of messages per second:

.. code-block:: console

   $ ros2 run joint_state_publisher joint_state_publisher pan_tilt.urdf --ros-args -p rate:=50

.. code-block:: console

   $ ros2 topic hz /joint_states
   average rate: 49.977
   	min: 0.013s max: 0.027s std dev: 0.00144s window: 49

``rate`` must be greater than 0; otherwise the node stops with
``Exception: "rate" must be greater than 0, got 0``.

Namespaces and changing the description
---------------------------------------

The node uses relative topic names, so it follows its namespace.
Run ``robot_state_publisher`` and ``joint_state_publisher`` in the same namespace:

.. code-block:: console

   $ ros2 run robot_state_publisher robot_state_publisher --ros-args -r __ns:=/robot1 -p robot_description:="$(cat pan_tilt.urdf)"

.. code-block:: console

   $ ros2 run joint_state_publisher joint_state_publisher --ros-args -r __ns:=/robot1

.. code-block:: console

   $ ros2 topic list | grep robot1
   /robot1/joint_states
   /robot1/robot_description
   $ ros2 topic echo --once --flow-style --field name /robot1/joint_states
   ['pan_joint', 'tilt_joint', 'left_finger_joint', 'right_finger_joint']
   ---

Every new description received on ``robot_description`` replaces the current one.
``pan_tilt_zoom.urdf`` is ``pan_tilt.urdf`` with an extra prismatic ``zoom_joint`` at the top
of the file.
Changing the description of ``robot_state_publisher`` updates both nodes:

.. code-block:: console

   $ ros2 param set /robot1/robot_state_publisher robot_description "$(cat pan_tilt_zoom.urdf)"
   Set parameter successful
   $ ros2 topic echo --once --flow-style --field name /robot1/joint_states
   ['zoom_joint', 'pan_joint', 'tilt_joint', 'left_finger_joint', 'right_finger_joint']
   ---

``joint_state_publisher`` logs ``Got description, configuring robot`` once more, and every
joint starts again from its starting value, even if a ``source_list`` topic had set it.

SDF and COLLADA descriptions
----------------------------

The node looks at the root tag of the description:

- ``<sdf>``: the joints of the first ``<model>`` are read.
  Limits come from ``<axis><limit><lower>`` and ``<upper>``; a revolute joint with limits of
  ±1e16 or more is treated as continuous.
- ``<COLLADA>`` (version 1.5.0 or later): the revolute joints of the first
  ``<kinematics_model>`` are read, and their limits are converted from degrees to radians.
  Mimic tags are not supported.
- Anything else is read as URDF.

For example, with the SDF model used by the package's tests, which has two revolute joints:

.. code-block:: console

   $ ros2 run joint_state_publisher joint_state_publisher multi_joint_robot.sdf

.. code-block:: console

   $ ros2 topic echo --once --flow-style /joint_states
   {header: {stamp: {sec: 1797461820, nanosec: 330983941}, frame_id: ''}, name: [j12, j23], position: [0.0, 0.0], velocity: [], effort: []}
   ---
