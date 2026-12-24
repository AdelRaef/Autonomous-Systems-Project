"""Dedicated ROS 2 Jazzy launch file for TASK 1 (Straight 10 m Single-Lane Full Speed).

Any future Task 1 adjustments go ONLY in task1.launch.py and task1_settings.yaml
so Task 2 stays completely untouched.

Run on the Raspberry Pi:
  ros2 launch ~/task1.launch.py
  ros2 launch ~/task1.launch.py speed:=1.25                 # test higher speed (always use decimal!)
  ros2 launch ~/task1.launch.py speed:=1.35 accel:=1.00     # test speed + launch ramp
  ros2 launch ~/task1.launch.py start_viewer:=false         # competition mode (lowest CPU/latency)
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    home = os.path.expanduser('~')
    here = os.path.dirname(os.path.abspath(__file__))

    cam_script = os.path.join(home, 'v4l2_cam_pub.py')
    viewer_script = os.path.join(home, 'mjpeg_viewer.py')
    hw_bridge_script = os.path.join(here, 'amr_hardware_bridge.py')
    mission_script = os.path.join(here, 'real_mission_controller.py')
    task1_params = os.path.join(here, 'task1_settings.yaml')

    enable_drive = LaunchConfiguration('enable_drive')
    start_camera = LaunchConfiguration('start_camera')
    start_viewer = LaunchConfiguration('start_viewer')
    lane_width_px = LaunchConfiguration('lane_width_px')
    smooth_alpha = LaunchConfiguration('smooth_alpha')
    speed = LaunchConfiguration('speed')
    accel = LaunchConfiguration('accel')
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument('enable_drive', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('start_camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_viewer', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('lane_width_px', default_value='600'),
        DeclareLaunchArgument('smooth_alpha', default_value='0.65'),
        DeclareLaunchArgument('speed', default_value='0.55'),
        DeclareLaunchArgument('accel', default_value='0.85'),
        DeclareLaunchArgument('params_file', default_value=task1_params),

        ExecuteProcess(
            cmd=['python3', '-u', cam_script],
            output='screen',
            name='v4l2_cam_pub',
            condition=IfCondition(start_camera),
        ),

        ExecuteProcess(
            cmd=['python3', '-u', viewer_script, '--topic', '/lane_debug_image'],
            output='screen',
            name='mjpeg_viewer',
            condition=IfCondition(start_viewer),
        ),

        Node(
            package='amr_perception',
            executable='lane_detector_node',
            name='lane_detector_node',
            output='screen',
            parameters=[{
                'two_lane_mode': False,
                'lane_width_px': ParameterValue(lane_width_px, value_type=int),
                'smooth_alpha': ParameterValue(smooth_alpha, value_type=float),
            }],
        ),

        ExecuteProcess(
            cmd=['python3', '-u', hw_bridge_script],
            output='screen',
            name='amr_hardware_bridge',
        ),

        ExecuteProcess(
            cmd=[
                'python3', '-u', mission_script,
                '--ros-args',
                '--params-file', params_file,
                '-p', 'task:=1',
                '-p', ['enable_drive:=', enable_drive],
                '-p', ['cruise_speed:=', speed],
                '-p', ['acceleration:=', accel],
            ],
            output='screen',
            name='real_mission_controller',
        ),
    ])
