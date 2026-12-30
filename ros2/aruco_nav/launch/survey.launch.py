"""The survey: the robot drives itself, finds the 4 tags and returns to HOME.

    ros2 launch aruco_nav survey.launch.py
    ros2 launch aruco_nav survey.launch.py wait:=true      starts when you call /survey_start
    ros2 launch aruco_nav survey.launch.py speed:=0.5      half speed
    ros2 launch aruco_nav survey.launch.py tour:=false     skip standing on each tag

Robot at HOME facing North and left alone: the gyro is zeroed first (8 s), then it
counts down and DRIVES. Ctrl-C stops it. Works over SSH. Everything goes to
~/aruco_data/ros2/survey_<time>/ (survey.json, survey_map.png, the recording).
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
          '/table_pose', '/tag_pictures', '/rosout']


def generate_launch_description():
    run = os.path.join(os.path.expanduser('~/aruco_data/ros2'), time.strftime('survey_%Y%m%d_%H%M%S'))
    num = lambda v: ParameterValue(v, value_type=float)                              # noqa: E731
    fast = lambda mm: num(PythonExpression([str(mm), ' * ', Arg('speed')]))          # noqa: E731
    table = {'table': Arg('table'), 'table_w_in': num(Arg('table_w_in')), 'table_l_in': num(Arg('table_l_in')),
             'run_dir': run}
    return LaunchDescription([
        DeclareLaunchArgument('table', default_value='test', choices=['test', 'competition']),
        DeclareLaunchArgument('table_w_in', default_value='0.0'),       # 0 = the table's own size
        DeclareLaunchArgument('table_l_in', default_value='0.0'),
        DeclareLaunchArgument('wait', default_value='false'),
        DeclareLaunchArgument('speed', default_value='1.0'),
        DeclareLaunchArgument('budget_s', default_value='240.0'),
        DeclareLaunchArgument('go_home', default_value='true'),
        DeclareLaunchArgument('tour', default_value='true'),        # stand on each tag after the search
        DeclareLaunchArgument('record', default_value='true'),
        Node(package='aruco_nav', executable='localiser_node', name='localiser_node', output='screen',
             parameters=[table]),
        Node(package='aruco_nav', executable='tags_node', name='tags_node', output='screen'),
        Node(package='aruco_nav', executable='survey_node', name='survey_node', output='screen',
             on_exit=Shutdown(), parameters=[table, {
                 'wait': ParameterValue(Arg('wait'), value_type=bool), 'budget_s': num(Arg('budget_s')),
                 'go_home': ParameterValue(Arg('go_home'), value_type=bool),
                 'tour': ParameterValue(Arg('tour'), value_type=bool),
                 'v_forward': fast(160.0), 'v_side': fast(85.0), 'v_reverse': fast(95.0)}]),
        ExecuteProcess(cmd=['bash', '-c', 'mkdir -p "$0" && exec ros2 bag record -o "$0/bag" "$@"', run] + TOPICS,
                       condition=IfCondition(Arg('record')), output='log'),
        # the survey steers on its own heading, so the keyboard heading hold is off
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share('aruco_bringup'), 'launch', 'bringup.launch.py')),
            launch_arguments={'rviz': 'false', 'heading_hold': 'false'}.items()),
    ])
