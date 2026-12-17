# Joint State Publisher GUI

A window with one slider for each movable joint of a robot described with URDF.
It publishes the slider positions as `sensor_msgs/msg/JointState` messages on `/joint_states`,
so that `robot_state_publisher` can publish the transforms of the robot, for example to look at it in RViz.

```bash
ros2 run joint_state_publisher_gui joint_state_publisher_gui my_robot.urdf
```

It is the `joint_state_publisher` node with a window on top, and accepts the same parameters.
See the [documentation](https://docs.ros.org/en/rolling/p/joint_state_publisher_gui/) for a getting started guide and tutorials.
