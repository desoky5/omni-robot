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

### joy_stick_pkg

Teleoperation with a PS5 DualSense controller. Publishes `geometry_msgs/Twist` on `/cmd_vel` at 10 Hz.

| Control | Motion |
|---|---|
| Left stick up/down | Forward/backward (`linear.x`, max 0.5 m/s) |
| Left stick left/right | Strafe (`linear.y`, max 0.5 m/s) |
| Right stick left/right | Turn (`angular.z`, max 1 rad/s) |

To use the controller without root, create `/etc/udev/rules.d/70-dualsense.rules`:

```
KERNEL=="hidraw*", SUBSYSTEM=="hidraw", ATTRS{idVendor}=="054c", ATTRS{idProduct}=="0ce6", MODE="0666"
KERNEL=="hidraw*", SUBSYSTEM=="hidraw", KERNELS=="0005:054C:0CE6.*", MODE="0666"
```

Then run `sudo udevadm control --reload-rules && sudo udevadm trigger`, reconnect the controller and start the node:

```bash
ros2 run joy_stick_pkg joy_stick_node
```

`omni_base` listens on `wheel_speeds`, not `/cmd_vel`, so driving the real robot also needs a kinematics node to convert between them.

