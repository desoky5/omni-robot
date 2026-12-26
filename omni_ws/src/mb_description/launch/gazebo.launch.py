import os
import subprocess
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro
from os.path import join


def make_sdf(urdf_xml):
    """Convert URDF to SDF and restore the expressed_in attribute that gets lost."""
    out_dir = tempfile.mkdtemp(prefix='mb_')
    urdf_path = os.path.join(out_dir, 'mb.urdf')
    sdf_path = os.path.join(out_dir, 'mb.sdf')

    with open(urdf_path, 'w') as f:
        f.write(urdf_xml)

    sdf = subprocess.check_output(['gz', 'sdf', '-p', urdf_path], text=True)
    sdf = sdf.replace('<sdf ', "<sdf xmlns:gz='http://gazebosim.org/schema' ", 1)
    sdf = sdf.replace('<fdir1>', "<fdir1 gz:expressed_in='base_link'>")

    if 'gz:expressed_in' not in sdf:
        raise RuntimeError('No fdir1 found: mecanum friction would not work')

    with open(sdf_path, 'w') as f:
        f.write(sdf)
    return sdf_path


def generate_launch_description():

    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_ros_gz_rbot = get_package_share_directory('mb_description')

    robot_description_file = os.path.join(pkg_ros_gz_rbot, 'urdf', 'mb.xacro')
    ros_gz_bridge_config = os.path.join(pkg_ros_gz_rbot, 'config', 'ros_gz_bridge_gazebo.yaml')

    urdf_xml = xacro.process_file(robot_description_file).toxml()
    sdf_path = make_sdf(urdf_xml)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': urdf_xml}],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r -v 4 empty.sdf'}.items()
    )

    spawn_robot = TimerAction(
        period=5.0,
        actions=[Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-file', sdf_path,
                '-name', 'mb',
                '-allow_renaming', 'false',
                '-x', '0.0',
                '-y', '0.0',
                '-z', '0.02',
                '-Y', '0.0'
            ],
            output='screen'
        )]
    )

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': ros_gz_bridge_config}],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        spawn_robot,
        ros_gz_bridge,
        robot_state_publisher,
    ])