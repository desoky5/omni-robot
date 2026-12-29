#!/usr/bin/env python3
"""
Kinematics of a 4-wheel mecanum robot: ROS 2 node + offline simulation.
Wheels: 1 front-left, 2 rear-left, 3 rear-right, 4 front-right.
Units: mm, seconds, radians (cmd_vel arrives in m/s and is converted).

ROS node:    ros2 run mecanum_kinematics wheel_speed_node
Simulation:  python3 wheel_speed_node.py --sim
"""
import sys

import numpy as np

# Robot parameters
R_WHEEL = 40.0           # wheel radius r
L = 216.31 / 2           # half length
W = 200.83 / 2           # half width
K = L + W                # 208.57 mm

PUBLISH_RATE = 20.0      # Hz (task needs at least 10)
CMD_TIMEOUT = 0.5        # s without cmd_vel before stopping
TASK_ORDER = [0, 3, 1, 2]  # report (FL, RL, RR, FR) -> task (FL, FR, RL, RR)

# Inverse kinematics matrix: phi_dot = (1/r) * J * [vx, vy, wz]
J = np.array([
    [1, -1, -K],
    [1,  1, -K],
    [1, -1,  K],
    [1,  1,  K],
])

# Forward kinematics matrix: [vx, vy, wz] = F * phi_dot
F = (R_WHEEL / 4) * np.array([
    [ 1,    1,    1,   1],
    [-1,    1,   -1,   1],
    [-1/K, -1/K,  1/K, 1/K],
])


def inverse_kinematics(vx, vy, wz):
    """Robot velocity (mm/s, mm/s, rad/s) -> wheel speeds (rad/s), report order."""
    return J @ np.array([vx, vy, wz], dtype=float) / R_WHEEL


def forward_kinematics(phi_dot):
    """Wheel speeds (rad/s, report order) -> robot velocity [vx, vy, wz]."""
    return F @ np.asarray(phi_dot, dtype=float)


def update_pose(pose, phi_dot, dt):
    """Integrate the global pose [x, y, theta] over dt (midpoint method)."""
    x, y, th = pose
    vx, vy, wz = forward_kinematics(phi_dot)
    th_mid = th + wz * dt / 2
    c, s = np.cos(th_mid), np.sin(th_mid)
    return np.array([
        x + (c * vx - s * vy) * dt,
        y + (s * vx + c * vy) * dt,
        th + wz * dt,
    ])


def simulate(commands, dt=0.01):
    """commands: list of (vx, vy, wz, duration). Returns an array of poses."""
    poses = [np.zeros(3)]
    for vx, vy, wz, duration in commands:
        phi_dot = inverse_kinematics(vx, vy, wz)
        for _ in range(round(duration / dt)):
            poses.append(update_pose(poses[-1], phi_dot, dt))
    return np.array(poses)


def run_node(args=None):
    """ROS 2 node: cmd_vel (Twist) -> wheel_speeds (Float64MultiArray)."""
    # Imported here so that the simulation also runs without ROS
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Float64MultiArray

    class WheelSpeedNode(Node):
        def __init__(self):
            super().__init__('wheel_speed_node')
            self.cmd = Twist()
            self.last_cmd_time = None
            self.create_subscription(Twist, 'cmd_vel', self.cmd_callback, 10)
            self.pub = self.create_publisher(
                Float64MultiArray, 'wheel_speeds', 10)
            self.create_timer(1.0 / PUBLISH_RATE, self.publish_speeds)

        def cmd_callback(self, msg):
            self.cmd = msg
            self.last_cmd_time = self.get_clock().now()

        def publish_speeds(self):
            stale = (self.last_cmd_time is None or
                     (self.get_clock().now() - self.last_cmd_time).nanoseconds
                     > CMD_TIMEOUT * 1e9)
            cmd = Twist() if stale else self.cmd
            phi = inverse_kinematics(cmd.linear.x * 1000,   # m/s -> mm/s
                                     cmd.linear.y * 1000,
                                     cmd.angular.z)
            msg = Float64MultiArray()
            msg.data = phi[TASK_ORDER].tolist()
            log_msg = (f"cmd_vel: [{cmd.linear.x:.3f}, {cmd.linear.y:.3f}, "
                       f"{cmd.angular.z:.3f}] -> wheel_speeds: "
                       f"[{', '.join(f'{v:.3f}' for v in msg.data)}]")
            self.get_logger().info(log_msg)
            self.pub.publish(msg)

    rclpy.init(args=args)
    node = WheelSpeedNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def run_simulation():
    tests = {
        "Forward": (200, 0, 0),
        "Left": (0, 200, 0),
        "Rotate CCW": (0, 0, 1),
        "Diagonal": (200, 200, 0),
    }
    for name, v in tests.items():
        phi = inverse_kinematics(*v)
        print(f"{name:11s} wheels [rad/s]: {np.round(phi, 3)}"
              f"  ->  velocity: {np.round(forward_kinematics(phi), 3)}")

    # Square path (500 mm side) with constant heading, then one full turn
    path = simulate([
        (200, 0, 0, 2.5),
        (0, 200, 0, 2.5),
        (-200, 0, 0, 2.5),
        (0, -200, 0, 2.5),
        (0, 0, np.pi / 2, 4.0),
    ])
    print("Final pose [x, y, theta]:", np.round(path[-1], 3))

    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("Install matplotlib to see the plot: pip install matplotlib")
    else:
        plt.plot(path[:, 0], path[:, 1])
        plt.xlabel("x [mm]")
        plt.ylabel("y [mm]")
        plt.title("Robot trajectory")
        plt.axis("equal")
        plt.grid(True)
        plt.show()


def main(args=None):
    if "--sim" in sys.argv:
        run_simulation()
    else:
        run_node(args)


if __name__ == "__main__":
    main()