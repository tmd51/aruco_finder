"""Robot hardware + model. Nothing drives until something publishes /cmd_vel.

    ros2 launch aruco_bringup bringup.launch.py              with RViz
    ros2 launch aruco_bringup bringup.launch.py rviz:=false  over SSH
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# the sensor libraries, copied from the aruco_finder venv by setup_bringup.sh
LIBS = os.path.expanduser('~/ros2_ws/python_libs')


def generate_launch_description():
    here = get_package_share_directory('aruco_bringup')
    urdf = os.path.join(get_package_share_directory('aruco_mecanum_description'),
                        'urdf', 'aruco_mecanum.urdf.xacro')
    cfg = os.path.join(here, 'config', 'robot.yaml')

    def hw(name, *more, **kw):
        return Node(package='aruco_bringup', executable=name, name=name, parameters=[cfg, *more],
                    output='screen', **kw)

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true' if os.environ.get('DISPLAY') else 'false'),
        DeclareLaunchArgument('heading_hold', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(Command(['xacro ', urdf]), value_type=str)}]),
        hw('pico_node', {'heading_hold': ParameterValue(LaunchConfiguration('heading_hold'), value_type=bool)}),
        hw('lidar_node'),
        hw('sensors_node', additional_env={
            'PYTHONPATH': LIBS + os.pathsep + os.environ.get('PYTHONPATH', '')}),
        hw('odometry_node'),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', os.path.join(here, 'rviz', 'bringup.rviz')]),
    ])
