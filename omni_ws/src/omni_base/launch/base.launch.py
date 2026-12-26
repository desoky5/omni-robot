"""Start the robot base: STM32 bridge, odometry and robot model."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    config = os.path.join(get_package_share_directory('omni_base'), 'config', 'base.yaml')
    model = os.path.join(get_package_share_directory('mb_description'), 'urdf', 'mb.xacro')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/serial0',
                              description='Serial port of the STM32'),
        Node(
            package='omni_base',
            executable='base_bridge',
            parameters=[config, {'port': LaunchConfiguration('port')}],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': xacro.process_file(model).toxml()}],
        ),
    ])
