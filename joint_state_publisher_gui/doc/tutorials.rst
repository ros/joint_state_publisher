Tutorials
=========

These tutorials use ``demo_arm.urdf`` from :doc:`getting_started`.
Unless a section says otherwise, start ``robot_state_publisher`` and the GUI in two terminals as
shown there, and use a third terminal for the ``ros2`` commands.

To print only the positions, the commands below use:

.. code-block:: bash

   ros2 topic echo /joint_states --once --field position

The positions are in the order of the ``name`` field: ``shoulder``, ``elbow``, ``wrist_roll``,
``finger_left_joint`` and ``finger_right_joint``.

Move the joints
---------------

Each slider goes from the lower to the upper limit of its joint.
The box above the slider shows the current position, and you can also type in it.

Type a value
^^^^^^^^^^^^

Click the box of ``shoulder``, type ``0.8`` and press :kbd:`Enter`.
The slider moves and the new value is published:

.. image:: images/edit.png
   :alt: The shoulder box shows 0.800 and its slider moved to the right.

.. code-block:: text

   array('d', [0.8, 1.5, 0.0, 0.0, 0.0])

A typed value is published as you typed it.
A value outside the limits is clamped: typing ``5`` sets ``shoulder`` to its upper limit, 1.57.

.. image:: images/clamp.png
   :alt: The shoulder box shows 1.570 and its slider is at the right end.

.. code-block:: text

   array('d', [1.57, 1.5, 0.0, 0.0, 0.0])

If the text is not a number, for example ``abc`` or ``nan``, the box goes back to the previous
value and nothing changes.

Randomize and Center
^^^^^^^^^^^^^^^^^^^^

**Randomize** moves every slider to a random position within its limits:

.. image:: images/randomize.png
   :alt: All sliders at random positions.

.. code-block:: text

   array('d', [-0.821424, 2.3922, -2.054601595447725, 0.032412, 0.032412])

**Center** moves every slider back to its starting position:

.. image:: images/center.png
   :alt: All sliders back at their starting positions; elbow shows 1.500.

.. code-block:: text

   array('d', [0.0, 1.5, 0.0, 0.0, 0.0])

Both buttons also print a line in the terminal of the GUI, ``Randomizing`` or ``Centering``.

How each kind of joint is shown
-------------------------------

The GUI creates a slider for each joint that can move on its own:

* **revolute** and **prismatic** joints get a slider from ``lower`` to ``upper``, in radians or
  meters.
  If ``use_smallest_joint_limits`` is true (the default), the ``soft_lower_limit`` and
  ``soft_upper_limit`` of a ``<safety_controller>`` are used when they are narrower.
* **continuous** joints get a slider from -π to π.
* **mimic** joints get no slider.
  They are published with the value of the joint they mimic, times ``multiplier``, plus ``offset``.
* **fixed** joints get no slider and are not published.
* A revolute or prismatic joint whose ``lower`` and ``upper`` limits are equal gets no slider, but
  it is still published at that value.

Set ``finger_left_joint`` to ``0.03``: ``finger_right_joint``, which mimics it, follows.

.. image:: images/mimic.png
   :alt: finger_left_joint box shows 0.030.

.. code-block:: text

   array('d', [0.0, 1.5, 0.0, 0.03, 0.03])

Velocity and effort limits are not used.
By default only positions are published; see the ``publish_default_velocities`` and
``publish_default_efforts`` parameters of ``joint_state_publisher``.

Set the starting positions
--------------------------

Each joint starts at 0, or at the middle of its range if 0 is outside it.
The ``zeros`` parameter sets a different starting position for some joints.
**Center** also goes back to these positions.

.. code-block:: bash

   ros2 run joint_state_publisher_gui joint_state_publisher_gui demo_arm.urdf \
     --ros-args -p zeros.shoulder:=0.5 -p zeros.wrist_roll:=-1.0

.. image:: images/zeros.png
   :alt: shoulder starts at 0.500 and wrist_roll at -1.000.

.. code-block:: text

   array('d', [0.4998880000000001, 1.5, -1.00028310090299, 0.0, 0.0])

Positions set by **Center**, by ``zeros`` or by dragging a slider have the resolution of the slider,
which has 10000 steps between the limits.
That is why ``0.5`` is published as ``0.4998880000000001``.
To publish an exact value, type it in the box.

Follow another source of joint states
-------------------------------------

With the ``source_list`` parameter, the GUI subscribes to other ``sensor_msgs/msg/JointState``
topics.
When a message arrives there, the joints it names take its values and their sliders move.
This is useful to start from the positions of a real robot or a simulator, and then move some
joints by hand.

Start the GUI with a source topic:

.. code-block:: bash

   ros2 run joint_state_publisher_gui joint_state_publisher_gui demo_arm.urdf \
     --ros-args -p "source_list:=['/arm_driver/joint_states']"

In another terminal, publish a position for ``elbow`` on that topic:

.. code-block:: bash

   ros2 topic pub --once -w 1 /arm_driver/joint_states sensor_msgs/msg/JointState \
     "{name: [elbow], position: [2.0]}"

The ``elbow`` slider moves to 2.0 and the other joints keep their values:

.. image:: images/source.png
   :alt: elbow box shows 2.000.

.. code-block:: text

   array('d', [0.0, 2.0, 0.0, 0.0, 0.0])

Do not add ``/joint_states`` itself to ``source_list``: the GUI would read its own messages back.

Change the robot while the GUI runs
-----------------------------------

The GUI keeps listening on ``/robot_description``.
When a new URDF arrives, it rebuilds the sliders.

For example, make a copy of the URDF where ``elbow`` cannot move (``lower`` and ``upper`` both
``1.0``), save it as ``locked_elbow.urdf``, and give it to ``robot_state_publisher``, which
publishes it again:

.. code-block:: bash

   ros2 param set /robot_state_publisher robot_description "$(cat locked_elbow.urdf)"

.. code-block:: text

   Set parameter successful

The ``elbow`` slider disappears, and ``elbow`` is published at 1.0:

.. image:: images/after_reload.png
   :alt: The window now has sliders for shoulder, wrist_roll and finger_left_joint only.

Window layout
-------------

The sliders are placed in rows, and as many columns as fit in the width of the window.
Make the window wider to see more joints at once:

.. image:: images/wide.png
   :alt: The window made wider shows the four sliders in two columns.

If the joints do not fit in the window, a scroll bar appears.

Start the GUI from a launch file
--------------------------------

A launch file can read the URDF from a file, which avoids the YAML parsing problem of
``-p robot_description:=...`` mentioned in :doc:`getting_started`.
These launch files start ``robot_state_publisher`` and the GUI, and set a starting position for
``shoulder``.
Save them next to ``demo_arm.urdf``.

``gui.launch.py``:

.. code-block:: python

   from pathlib import Path

   from launch import LaunchDescription
   from launch_ros.actions import Node


   def generate_launch_description():
       urdf = (Path(__file__).parent / 'demo_arm.urdf').read_text()
       return LaunchDescription([
           Node(
               package='robot_state_publisher',
               executable='robot_state_publisher',
               parameters=[{'robot_description': urdf}],
           ),
           Node(
               package='joint_state_publisher_gui',
               executable='joint_state_publisher_gui',
               parameters=[{'zeros.shoulder': 0.5}],
           ),
       ])

``gui.launch.xml``:

.. code-block:: xml

   <launch>
     <let name="urdf" value="$(command 'cat $(dirname)/demo_arm.urdf')"/>
     <node pkg="robot_state_publisher" exec="robot_state_publisher">
       <param name="robot_description" value="$(var urdf)" type="str"/>
     </node>
     <node pkg="joint_state_publisher_gui" exec="joint_state_publisher_gui">
       <param name="zeros.shoulder" value="0.5"/>
     </node>
   </launch>

``gui.launch.yaml``:

.. code-block:: yaml

   launch:
   - let:
       name: urdf
       value: $(command 'cat $(dirname)/demo_arm.urdf')
   - node:
       pkg: robot_state_publisher
       exec: robot_state_publisher
       param:
       - name: robot_description
         value: $(var urdf)
         type: str
   - node:
       pkg: joint_state_publisher_gui
       exec: joint_state_publisher_gui
       param:
       - name: zeros.shoulder
         value: 0.5

Start any of them:

.. code-block:: bash

   ros2 launch gui.launch.py

While it runs, ``/joint_states`` shows the starting position of ``shoulder``:

.. code-block:: text

   array('d', [0.4998880000000001, 1.5, 0.0, 0.0, 0.0])

To use the GUI only while debugging, start ``joint_state_publisher`` or
``joint_state_publisher_gui`` depending on a launch argument, as the ``display.launch.py`` file
of ``urdf_launch`` does with its ``jsp_gui`` argument.
