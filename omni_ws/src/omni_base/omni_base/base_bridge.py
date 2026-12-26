"""ROS 2 node between cmd_vel and the STM32."""
import math
import signal
from time import monotonic

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from omni_base import protocol
from omni_base.kinematics import limit, Mecanum, move, tick_difference
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
import serial
from tf2_ros import TransformBroadcaster

COMMAND_PERIOD = 0.02      # 50 Hz, zeros included
READ_PERIOD = 0.01
CONNECT_PERIOD = 0.5       # HELLO or port retry
LINK_TIMEOUT = 0.5         # no feedback: say HELLO again


class BaseBridge(Node):

    def __init__(self):
        super().__init__('base_bridge')
        self.port = self.declare_parameter('port', '/dev/serial0').value
        self.geometry = Mecanum(
            self.declare_parameter('wheel_radius', 0.04).value,
            self.declare_parameter('wheelbase', 0.2167).value,
            self.declare_parameter('track', 0.2455).value,
            self.declare_parameter('center_x', -0.033).value)
        self.max_wheel_speed = self.declare_parameter('max_wheel_speed', 8.0).value
        self.ticks_per_rev = self.declare_parameter('ticks_per_rev', 3960.0).value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 0.5).value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.publish_tf = self.declare_parameter('publish_tf', True).value
        self.joint_names = self.declare_parameter(
            'joint_names',
            ['wheel1_joint', 'wheel4_joint', 'wheel2_joint', 'wheel3_joint']).value

        self.serial = None
        self.parser = protocol.Parser()
        self.connected = False
        self.last_feedback = 0.0
        self.last_flags = 0
        self.last_ticks = None
        self.wheel_angles = [0.0] * 4
        self.pose = (0.0, 0.0, 0.0)
        self.command = (0.0, 0.0, 0.0)
        self.command_time = -math.inf

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.create_timer(CONNECT_PERIOD, self.keep_connected)
        self.create_timer(COMMAND_PERIOD, self.send_command)
        self.create_timer(READ_PERIOD, self.receive)

    # ---- Serial port ------------------------------------------------------

    def keep_connected(self):
        if self.serial is None:
            try:
                self.serial = serial.Serial(self.port, 115200, timeout=0, write_timeout=0.1)
            except (serial.SerialException, OSError) as e:
                self.get_logger().warning(f'Cannot open {self.port}: {e}',
                                          throttle_duration_sec=5.0)
                return
            self.parser = protocol.Parser()
            self.get_logger().info(f'Opened {self.port}, waiting for the STM32')
        if self.connected and monotonic() - self.last_feedback > LINK_TIMEOUT:
            self.connected = False
            self.get_logger().error('No feedback from the STM32, reconnecting')
        if not self.connected:
            self.write(protocol.hello())

    def write(self, data):
        if self.serial is None:
            return
        try:
            self.serial.write(data)
        except (serial.SerialException, OSError) as e:
            self.lose_port(e)

    def lose_port(self, error):
        self.get_logger().error(f'Serial port lost: {error}')
        self.serial.close()
        self.serial = None
        self.connected = False

    # ---- Commands ---------------------------------------------------------

    def on_cmd_vel(self, msg):
        command = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(math.isfinite(v) for v in command):
            self.get_logger().warning('Ignored a cmd_vel that is not a number',
                                      throttle_duration_sec=1.0)
            return
        self.command = command
        self.command_time = monotonic()

    def send_command(self):
        if not self.connected:
            return
        if monotonic() - self.command_time > self.cmd_timeout:
            self.command = (0.0, 0.0, 0.0)
        wheels = self.geometry.inverse(*self.command)
        self.write(protocol.wheel_vel(limit(wheels, self.max_wheel_speed)))

    def stop(self):
        """Stop the motors before the node exits."""
        if self.serial is not None:
            self.write(protocol.stop())
        if self.serial is not None:
            self.serial.close()

    # ---- Feedback ---------------------------------------------------------

    def receive(self):
        if self.serial is None:
            return
        try:
            data = self.serial.read(1024)
        except (serial.SerialException, OSError) as e:
            self.lose_port(e)
            return
        speeds = None
        for msg_type, payload in self.parser.feed(data):
            if msg_type == protocol.HELLO_ACK:
                self.on_hello_ack(payload[0])
            elif msg_type == protocol.FEEDBACK and self.connected:
                _, ticks, speeds = protocol.read_feedback(payload)
                self.last_feedback = monotonic()
                self.add_movement(ticks)
            elif msg_type == protocol.STATUS:
                self.on_status(payload[0], int.from_bytes(payload[1:3], 'little'))
        if speeds is not None:
            self.publish(speeds)

    def on_hello_ack(self, version):
        if version != protocol.VERSION:
            self.get_logger().error(
                f'STM32 uses protocol v{version}, this node v{protocol.VERSION}: not driving',
                throttle_duration_sec=5.0)
            return
        self.connected = True
        self.last_feedback = monotonic()
        self.last_ticks = None         # the STM32 may have restarted from zero
        self.get_logger().info('Connected to the STM32')

    def on_status(self, flags, crc_errors):
        if flags != self.last_flags:
            self.get_logger().info(f'STM32 flags={flags:#04x}, crc errors={crc_errors}')
        self.last_flags = flags

    def add_movement(self, ticks):
        if self.last_ticks is not None:
            turned = [tick_difference(new, old) * math.tau / self.ticks_per_rev
                      for new, old in zip(ticks, self.last_ticks)]
            self.wheel_angles = [a + d for a, d in zip(self.wheel_angles, turned)]
            self.pose = move(self.pose, *self.geometry.forward(turned))
        self.last_ticks = ticks

    def publish(self, speeds):
        stamp = self.get_clock().now().to_msg()
        x, y, theta = self.pose
        vx, vy, wz = self.geometry.forward(speeds)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = math.sin(theta / 2)
        odom.pose.pose.orientation.w = math.cos(theta / 2)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)

        joints = JointState()
        joints.header.stamp = stamp
        joints.name = self.joint_names
        joints.position = self.wheel_angles
        joints.velocity = list(speeds)
        self.joint_pub.publish(joints)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.rotation = odom.pose.pose.orientation
            self.tf.sendTransform(tf)


def main():
    # Handle Ctrl+C here, so CMD_STOP is sent before ROS shuts down.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, signal.default_int_handler)
    node = BaseBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
