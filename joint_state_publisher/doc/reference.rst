Reference
=========

Command line
------------

.. code-block:: text

   ros2 run joint_state_publisher joint_state_publisher [description_file] [--ros-args ...]

``description_file``
  Optional path to a URDF, SDF or COLLADA file.
  Without it, the node waits for a description on the ``robot_description`` topic.

The node is named ``joint_state_publisher``.

Topics
------

All names are relative, so they follow the node's namespace and can be remapped.

.. list-table::
   :header-rows: 1
   :widths: 25 30 45

   * - Topic
     - Type
     - Use
   * - ``joint_states``
     - ``sensor_msgs/msg/JointState``
     - Published, every ``1 / rate`` seconds
   * - ``robot_description``
     - ``std_msgs/msg/String``
     - Subscribed, transient local, depth 1
   * - each topic in ``source_list``
     - ``sensor_msgs/msg/JointState``
     - Subscribed, depth 10

The ``robot_description`` subscription is always created, even when a file is given.
Each description received replaces the current one.

Parameters
----------

.. list-table::
   :header-rows: 1
   :widths: 32 12 12 44

   * - Name
     - Type
     - Default
     - Description
   * - ``rate``
     - integer
     - 10
     - Messages per second; must be > 0
   * - ``publish_default_positions``
     - bool
     - true
     - Publish the starting positions
   * - ``publish_default_velocities``
     - bool
     - false
     - Publish a velocity of 0
   * - ``publish_default_efforts``
     - bool
     - false
     - Publish an effort of 0
   * - ``use_mimic_tags``
     - bool
     - true
     - Honor ``<mimic>`` tags in URDF
   * - ``use_smallest_joint_limits``
     - bool
     - true
     - Narrow limits with ``<safety_controller>``
   * - ``source_list``
     - string array
     - ``[]``
     - ``JointState`` topics to read values from
   * - ``delta``
     - double
     - 0.0
     - Amount to move each joint per message
   * - ``zeros.<joint>``
     - double
     - not set
     - Starting value of ``<joint>``
   * - ``dependent_joints.<joint>.parent``
     - string
     - not set
     - Joint that ``<joint>`` follows
   * - ``dependent_joints.<joint>.factor``
     - double
     - 1.0
     - Multiplier applied to the parent
   * - ``dependent_joints.<joint>.offset``
     - double
     - 0.0
     - Offset added to the parent

``zeros`` and ``dependent_joints`` are maps: each entry is its own parameter, such as
``zeros.tilt_joint``, or a nested map in a parameter file.

All parameters are read once, when the node starts.

Joint values
------------

For each published joint, the value in a message is chosen like this:

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Joint
     - Value
   * - Mimic or dependent joint
     - ``parent * multiplier + offset`` for the position, ``parent * multiplier`` for the
       velocity, the parent's effort (``factor`` and ``offset`` for ``dependent_joints``,
       which wins over a ``<mimic>`` tag)
   * - Any other joint
     - The starting value at first; then the last value received on any ``source_list``
       topic; in both cases moved by ``delta`` on each message

Starting value: the ``zeros`` entry if there is one, else 0 if it is within the limits, else
the middle of the limits.

Limits: the ``<limit>`` values (-pi and pi for continuous joints), narrowed by
``<safety_controller>`` soft limits when ``use_smallest_joint_limits`` is true.
They bound the starting value and the motion from ``delta``, but not values from ``zeros`` or
source topics.

A message has a ``position`` array if any joint has a position or the robot has mimic joints,
a ``velocity`` array if any joint has a velocity, and an ``effort`` array if any joint has an
effort; joints without a value get 0.

Errors
------

The node stops with one of these errors when the description is not valid:

- ``Limits must be specified for joint "<name>" of type "<type>"``, and the same message for a
  missing ``lower`` or ``upper`` limit.
- ``"<limit>" limit must be a float for joint "<name>" of type "<type>"``.
- ``URDF must have a "robot" tag``, ``SDF must have a "model" tag``, and the COLLADA
  equivalents.
- ``Found an infinite recursive mimic chain: [...]``, when mimic joints loop.
- ``Parent "<parent>" of dependent joint "<name>" is not a movable joint of the robot``, for a
  ``dependent_joints`` entry whose ``parent`` is not in the description.
