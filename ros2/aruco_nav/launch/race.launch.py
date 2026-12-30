"""The 150 s race, from the newest survey (or survey:=<run folder>).

    ros2 launch aruco_nav race.launch.py                     waits for the JSumo start
    ros2 launch aruco_nav race.launch.py start:=now          3 s countdown instead
    ros2 launch aruco_nav race.launch.py speed:=0.7          the speed of the survey's tour

Robot at HOME facing North and left alone for the gyro zero. It prints the leg
times and the plan, then waits for the start. Ctrl-C (or the JSumo signal going
LOW) stops it. Everything goes to ~/aruco_data/ros2/race_<time>/.
"""
import os
import time

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as Arg
from launch.substitutions import PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

TOPICS = ['/scan', '/odom', '/imu', '/joint_states', '/cmd_vel', '/tof/left', '/tof/right', '/tof/rear',
          '/table_pose', '/rosout']


def generate_launch_description():
    run = os.path.join(os.path.expanduser('~/aruco_data/ros2'), time.strftime('race_%Y%m%d_%H%M%S'))
    num = lambda v: ParameterValue(v, value_type=float)                              # noqa: E731
    fast = lambda mm: num(PythonExpression([str(mm), ' * ', Arg('speed')]))          # noqa: E731
    table = {'table': Arg('table'), 'table_w_in': num(Arg('table_w_in')), 'table_l_in': num(Arg('table_l_in')),
             'run_dir': run}
    return LaunchDescription([
        DeclareLaunchArgument('table', default_value='test', choices=['test', 'competition']),
        DeclareLaunchArgument('table_w_in', default_value='0.0'),
        DeclareLaunchArgument('table_l_in', default_value='0.0'),
        DeclareLaunchArgument('survey', default_value=''),             # '' = the newest
        DeclareLaunchArgument('start', default_value='jsumo', choices=['jsumo', 'now']),
        DeclareLaunchArgument('speed', default_value='0.7'),
        DeclareLaunchArgument('race_s', default_value='150.0'),
        DeclareLaunchArgument('margin_s', default_value='6.0'),
        DeclareLaunchArgument('record', default_value='true'),
        Node(package='aruco_nav', executable='localiser_node', name='localiser_node', output='screen',
             parameters=[table]),
        Node(package='aruco_nav', executable='race_node', name='race_node', output='screen',
             on_exit=Shutdown(), parameters=[table, {
                 'survey': Arg('survey'), 'start': Arg('start'), 'race_s': num(Arg('race_s')),
                 'margin_s': num(Arg('margin_s')),
                 'v_forward': fast(160.0), 'v_side': fast(85.0), 'v_reverse': fast(95.0)}]),
        ExecuteProcess(cmd=['bash', '-c', 'mkdir -p "$0" && exec ros2 bag record -o "$0/bag" "$@"', run] + TOPICS,
                       condition=IfCondition(Arg('record')), output='log'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share('aruco_bringup'), 'launch', 'bringup.launch.py')),
            launch_arguments={'rviz': 'false', 'heading_hold': 'false'}.items()),
    ])
