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

### omni_base

Drives the robot. Takes `cmd_vel` (`geometry_msgs/Twist`), sends wheel speeds to the STM32 over serial with pyserial, and
publishes `odom`, `joint_states` and the `odom` to `base_link` transform.

```bash
sudo apt install python3-serial
ros2 launch omni_base base.launch.py port:=/dev/serial0
```

Drive it from the keyboard, in another terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=0.6 -p repeat_rate:=10.0
```

- The robot stops 0.5 s after the last `cmd_vel`, so the sender must repeat it. The STM32 also stops by itself after
  200 ms without a command from this node.
- Settings are in `omni_base/config/base.yaml`. **Measure `wheelbase` and `track` on the real robot**, between wheel
  centres: the 3D model gives a track of about 0.246 m, but the kinematics document and Gazebo use 0.20083 m.
- Tests: `colcon test --packages-select omni_base && colcon test-result --verbose`

Without hardware, run the simulated STM32 (`firmware/stm32/tests/sim_stm32.c`, on the `firmware` branch) and pass the port
it prints as `port:=`. The node has only been tested this way so far, not on the real robot.
