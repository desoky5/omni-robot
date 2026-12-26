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

Serial bridge between ROS 2 and the STM32 (pyserial). It has no kinematics: the kinematics node connects through topics.
Wheel order everywhere: **FL, FR, RL, RR**. Positive drives the robot forward.

| Topic | Type | Direction | Content |
|---|---|---|---|
| `wheel_speeds` | `std_msgs/Float64MultiArray` | kinematics node to bridge | 4 target speeds in rad/s |
| `joint_states` | `sensor_msgs/JointState` | bridge to kinematics node | Wheel angles (rad) and measured speeds (rad/s), 100 Hz |

```bash
sudo apt install python3-serial
ros2 launch omni_base base.launch.py port:=/dev/serial0
```

Try it without a kinematics node (wheels off the ground):

```bash
ros2 topic pub -r 20 /wheel_speeds std_msgs/msg/Float64MultiArray "{data: [2.0, 2.0, 2.0, 2.0]}"
```

- Send `wheel_speeds` at 10 Hz or more: the robot stops 0.5 s after the last one. The STM32 also stops by itself after
  200 ms without a command from this node.
- The STM32 scales all four wheels down together when one is above its limit (8 rad/s for now).
- Tests: `colcon test --packages-select omni_base && colcon test-result --verbose`

Without hardware, run the simulated STM32 (`firmware/stm32/tests/sim_stm32.c`, on the `firmware` branch) and pass the port
it prints as `port:=`. The node has only been tested this way so far, not on the real robot.
