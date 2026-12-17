Getting started
===============

``joint_state_publisher_gui`` opens a window with one slider for each movable joint of a robot,
and publishes the slider positions on ``/joint_states``.
Together with ``robot_state_publisher``, it lets you move a robot model by hand, for example to
check a new URDF in RViz.

It is the same node as ``joint_state_publisher`` with a window on top, so it reads the URDF the
same way and accepts the same parameters.
See the `joint_state_publisher documentation <https://docs.ros.org/en/rolling/p/joint_state_publisher/>`__
for those parameters.

.. image:: images/data_flow.png
   :alt: The GUI reads the URDF, creates the sliders, and publishes /joint_states for robot_state_publisher.

An example robot
----------------

The examples in this documentation use a small arm with one joint of each kind.
Save it as ``demo_arm.urdf``:

.. literalinclude:: examples/demo_arm.urdf
   :language: xml

Start the GUI
-------------

Open three terminals and source your ROS 2 installation in each of them.

In the first terminal, start ``robot_state_publisher`` with the URDF.
It publishes the URDF on the ``/robot_description`` topic:

.. code-block:: bash

   ros2 run robot_state_publisher robot_state_publisher \
     --ros-args -p robot_description:="$(cat demo_arm.urdf)"

.. note::

   The value given with ``-p`` is read as YAML.
   A URDF that contains ``:`` followed by a space, for example in a comment, fails with
   ``Couldn't parse parameter override rule``.
   In that case, load the URDF from a launch file, as shown in :doc:`tutorials`.

In the second terminal, start the GUI:

.. code-block:: bash

   ros2 run joint_state_publisher_gui joint_state_publisher_gui

The GUI waits until it receives the URDF, and then creates the sliders:

.. code-block:: text

   [INFO] [joint_state_publisher]: Waiting for robot_description to be published on the robot_description topic...
   [INFO] [joint_state_publisher]: Centering
   [INFO] [joint_state_publisher]: Got description, configuring robot
   [INFO] [joint_state_publisher]: Centering

.. image:: images/startup.png
   :alt: The window with Randomize and Center buttons and four sliders; elbow shows 1.500.

The window has a slider for ``shoulder``, ``elbow``, ``wrist_roll`` and ``finger_left_joint``.
``finger_right_joint`` has no slider because it mimics ``finger_left_joint``, and
``camera_joint`` has none because it is fixed.

In the third terminal, look at what the GUI publishes:

.. code-block:: bash

   ros2 topic echo /joint_states --once

.. code-block:: text

   header:
     stamp:
       sec: 1797461198
       nanosec: 334023505
     frame_id: ''
   name:
   - shoulder
   - elbow
   - wrist_roll
   - finger_left_joint
   - finger_right_joint
   position:
   - 0.0
   - 1.5
   - 0.0
   - 0.0
   - 0.0
   velocity: []
   effort: []

Every movable joint starts at 0, or in the middle of its range if 0 is outside it.
That is why ``elbow``, limited to 0.5–2.5, starts at 1.5.

Move a slider, or type a value in the box next to the joint name and press :kbd:`Enter`, and run
the ``ros2 topic echo`` command again to see the new position.

To stop the GUI, close the window or press :kbd:`Ctrl+C` in its terminal.

Pass the URDF as a file
-----------------------

Instead of waiting for ``/robot_description``, the GUI can read the URDF from a file given as
argument:

.. code-block:: bash

   ros2 run joint_state_publisher_gui joint_state_publisher_gui demo_arm.urdf

It still subscribes to ``/robot_description``, and rebuilds the sliders if a new URDF is published
there.

See the robot move in RViz
--------------------------

The ``urdf_tutorial`` package starts ``robot_state_publisher``, the GUI and RViz with one command:

.. code-block:: bash

   ros2 launch urdf_tutorial display.launch.py model:=urdf/06-flexible.urdf

.. image:: images/gui_rviz.png
   :alt: RViz showing the robot next to the GUI after pressing Randomize.

Moving a slider moves the robot in RViz.
Add ``gui:=false`` to start ``joint_state_publisher`` without a window instead.

Next steps
----------

* :doc:`tutorials` covers every control in the window, how each kind of joint is shown, the starting
  positions, other sources of joint states, and launch files.
* :doc:`reference` lists the command line, the window controls, topics and parameters.
