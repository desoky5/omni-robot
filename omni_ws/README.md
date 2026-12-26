# omni_ws

ROS 2 Jazzy workspace for our 4-wheel Mecanum robot.

## Build

From `omni_ws`:

```bash
colcon build
source install/setup.bash
```

## Packages

### mb_description

URDF model of the robot (rollers at 45°), exported from Fusion 360 using `fusion360-urdf-ros2`.

View in RViz:

```bash
ros2 launch mb_description display.launch.py
```

Simulate in Gazebo:

```bash
ros2 launch mb_description gazebo.launch.py
```


