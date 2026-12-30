import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from dualsense_controller import DualSenseController


def deadzone(value, limit=0.1):
    if value is None or abs(value) < limit:
        return 0.0
    return float(value)


class TeleopNode(Node):
    def __init__(self):
        super().__init__('teleop_node')
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.linear_speed = 0.5   # m/s
        self.angular_speed = 1.0  # rad/s
        self.controller = None
        self.lost = False
        self.create_timer(0.1, self.read_controller)
        self.create_timer(1.0, self.connect)  # retry every second
        self.get_logger().info('Teleop Node Started.')

    def connect(self):
        if self.controller is not None:
            return
        try:
            controller = DualSenseController()
            self.lost = False
            controller.on_error(self.on_controller_error)
            controller.activate()
            self.controller = controller
            self.get_logger().info('Controller connected.')
        except Exception as e:
            self.get_logger().warn(f'Waiting for controller: {e}')

    def disconnect(self):
        if self.controller is None:
            return
        try:
            self.controller.deactivate()
        except Exception as e:
            self.get_logger().warn(f'Cleanup failed: {e}')
        self.controller = None

    def on_controller_error(self, error):
        self.lost = True  # runs in the library's thread

    def publish_twist(self, linear_x=0.0, linear_y=0.0, angular_z=0.0):
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.linear.y = float(linear_y)
        msg.angular.z = float(angular_z)
        self.publisher_.publish(msg)
        self.get_logger().info(
            f'x={msg.linear.x:.2f}, y={msg.linear.y:.2f}, z={msg.angular.z:.2f}')

    def read_controller(self):
        if self.lost:
            self.get_logger().error('Controller lost, stopping.')
            self.disconnect()
            self.lost = False

        if self.controller is None:
            self.publish_twist()  # zeros
            return

        forward = deadzone(self.controller.left_stick_y.value)
        sideways = deadzone(self.controller.left_stick_x.value)
        turn = deadzone(self.controller.right_stick_x.value)
        self.publish_twist(forward * self.linear_speed,
                           -sideways * self.linear_speed,
                           -turn * self.angular_speed)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = TeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_twist()  # stop the robot
        node.disconnect()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()