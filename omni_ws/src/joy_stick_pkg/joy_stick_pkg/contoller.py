import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from dualsense_controller import DualSenseController
from rclpy.signals import SignalHandlerOptions

def deadzone(value, limit=0.1):
    if value is None or abs(value) < limit:
        return 0.0
    return float(value)

class TeleopNode(Node):
    def __init__(self,controller: DualSenseController):
        super().__init__('teleop_node')
        self.controller = controller
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.linear_speed = 1  # m/s
        self.angular_speed = 1.5 # rad/s
        self.create_timer(0.1, self.read_controller)
        self.get_logger().info('Teleop Node Started.')

    def publish_twist(self, linear_x: float, linear_y: float, angular_z: float):
       msg = Twist()
       msg.linear.x = linear_x
       msg.linear.y = linear_y
       msg.angular.z = angular_z
       self.publisher_.publish(msg)
       self.get_logger().info(f'Published Twist: linear_x={linear_x}, linear_y={linear_y}, angular_z={angular_z}')

    def read_controller(self):
        forward = deadzone(self.controller.left_stick_y.value)
        sideways = deadzone(self.controller.left_stick_x.value)
        turn = deadzone(self.controller.right_stick_x.value)
        self.publish_twist(forward * self.linear_speed,
                           -sideways * self.linear_speed,
                           -turn * self.angular_speed)
        
def main(args=None):
    controller = DualSenseController()
    controller.activate()
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = TeleopNode(controller)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_twist(0.0, 0.0, 0.0)  # Stop the robot
        node.destroy_node()
        controller.deactivate()
        rclpy.shutdown()





if __name__ == '__main__':
    main()