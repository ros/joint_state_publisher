Reference
=========

Command line
------------

.. code-block:: text

   usage: joint_state_publisher_gui [-h] [urdf_file]

   positional arguments:
     urdf_file   URDF file to use

``urdf_file`` can be a URDF, SDF or COLLADA file.
Without it, the GUI waits for the robot description on the ``/robot_description`` topic.
In both cases it keeps listening on ``/robot_description`` and rebuilds the sliders when a new
description arrives.

ROS arguments go after ``--ros-args``, for example:

.. code-block:: bash

   ros2 run joint_state_publisher_gui joint_state_publisher_gui demo_arm.urdf \
     --ros-args -p zeros.shoulder:=0.5

The node is called ``joint_state_publisher``, like the node without a window.

Window
------

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Control
     - What it does
   * - **Randomize**
     - Moves every slider to a random position within its limits.
   * - **Center**
     - Moves every slider to its starting position (``zeros``, or 0, or the middle of the range).
   * - Slider
     - Sets the position of one joint, between its limits, in 10000 steps.
   * - Text box
     - Shows the position. Type a value and press :kbd:`Enter` to set it.

A typed value is used exactly; values outside the limits are clamped, and text that is not a
number is ignored.
**Randomize**, **Center** and values from source topics are also used exactly; only dragging a
slider is limited to its 10000 steps.

There is one slider for each revolute, prismatic and continuous joint, except mimic joints and
joints whose lower and upper limits are equal.
Continuous joints go from -π to π.
The sliders flow into columns when the window is wider, and a scroll bar appears when they do not
fit.

Closing the window or pressing :kbd:`Ctrl+C` stops the node.

Topics
------

.. list-table::
   :header-rows: 1
   :widths: 30 30 40

   * - Topic
     - Type
     - Description
   * - ``/joint_states`` (published)
     - ``sensor_msgs/msg/JointState``
     - Position of every movable joint, at ``rate`` Hz.
   * - ``/robot_description`` (subscribed)
     - ``std_msgs/msg/String``
     - Robot description used to create the sliders.
   * - ``source_list`` topics (subscribed)
     - ``sensor_msgs/msg/JointState``
     - Joint positions that move the sliders.

Parameters
----------

The GUI has no parameters of its own.
It accepts all the parameters of ``joint_state_publisher``, such as ``rate``, ``zeros``,
``source_list``, ``use_mimic_tags`` and ``use_smallest_joint_limits``.
See the `joint_state_publisher documentation <https://docs.ros.org/en/rolling/p/joint_state_publisher/>`__
for the full list.

Python API
----------

The package is meant to be used as an executable.
Its modules are listed in the API section of this documentation:

* ``joint_state_publisher_gui.joint_state_publisher_gui``: the ``JointStatePublisherGui`` window,
  the ``Slider`` widget and ``main()``.
* ``joint_state_publisher_gui.flow_layout``: the ``FlowLayout`` used to place the sliders.
