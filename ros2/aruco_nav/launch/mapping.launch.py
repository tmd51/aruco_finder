"""Drive by keyboard while your localiser and slam_toolbox both run.

    ros2 launch aruco_nav mapping.launch.py                     test table
    ros2 launch aruco_nav mapping.launch.py table:=competition
    ros2 launch aruco_nav mapping.launch.py table_w_in:=48 table_l_in:=96     any other size
RViz opens on the Pi's desktop and stays off over SSH.

Robot at HOME facing North. Everything is recorded to ~/aruco_data/ros2/map_<time>/.
"""
import os
import time

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

TOPICS = ['/scan', '/odom', '/imu', '/joint_states', '/cmd_vel', '/tof/left', '/tof/right', '/tof/rear',
          '/tf', '/tf_static', '/table_pose', '/pose', '/map', '/rosout']


def generate_launch_description():
    here = share('aruco_nav')
    run = os.path.join(os.path.expanduser('~/aruco_data/ros2'), time.strftime('map_%Y%m%d_%H%M%S'))

    def include(pkg, name, **args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share(pkg), 'launch', name)),
            launch_arguments=args.items())

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true' if os.environ.get('DISPLAY') else 'false'),
        DeclareLaunchArgument('table_w_in', default_value='0.0'),       # 0 = the table's own size
        DeclareLaunchArgument('table_l_in', default_value='0.0'),
        DeclareLaunchArgument('table', default_value='test', choices=['test', 'competition']),
        DeclareLaunchArgument('record', default_value='true'),
        Node(package='aruco_nav', executable='localiser_node', name='localiser_node', output='screen',
             parameters=[{'run_dir': run, 'table': LaunchConfiguration('table'),
                          'table_w_in': ParameterValue(LaunchConfiguration('table_w_in'), value_type=float),
                          'table_l_in': ParameterValue(LaunchConfiguration('table_l_in'), value_type=float)}]),
        # before the includes: they set an 'rviz' argument of their own
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', os.path.join(here, 'rviz', 'mapping.rviz')]),
        ExecuteProcess(cmd=['bash', '-c', 'mkdir -p "$0" && exec ros2 bag record -o "$0/bag" "$@"', run] + TOPICS,
                       condition=IfCondition(LaunchConfiguration('record')), output='log'),
        # its own launch file, because in Jazzy the node does nothing until it is
        # configured and activated, and this does that
        include('slam_toolbox', 'online_async_launch.py', use_sim_time='false',
                slam_params_file=os.path.join(here, 'config', 'slam.yaml')),
        include('aruco_bringup', 'bringup.launch.py', rviz='false'),
    ])
