"""One-command ROS 2 Jazzy full-system bring-up for the physical Raspberry Pi 5 AMR.

Brings up ALL subsystems in the exact integration order WITHOUT modifying teammate_camera_bundle:
  1. Camera + Lane Detector (teammate's untouched amr_perception/camera_perception.launch.py,
     with start_pid:=false so ONLY real_mission_controller publishes /cmd_vel).
  2. Low-Level Hardware Bridge (amr_hardware_bridge.py: Hiwonder 0x34 + MPU6050 0x68 + VL53L0X 0x29).
  3. Autonomous Mission Controller (real_mission_controller.py: Task 1 or Task 2).

Examples on the Raspberry Pi 5:
  # Task 1 (single lane, 10 m) — starts disarmed for safety:
  ros2 launch ~/amr_full_system.launch.py task:=1

  # Task 2 (two lanes, obstacles at 4 m right & 8 m left):
  ros2 launch ~/amr_full_system.launch.py task:=2

  # Arm the robot once placed on the start line (in Terminal 2):
  ros2 param set /real_mission_controller enable_drive true

  # Optional: disable browser MJPEG viewer during competition runs to save CPU/Wi-Fi:
  ros2 launch ~/amr_full_system.launch.py task:=2 start_viewer:=false
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    home = os.path.expanduser('~')
    here = os.path.dirname(os.path.abspath(__file__))

    cam_script = os.path.join(home, 'v4l2_cam_pub.py')
    viewer_script = os.path.join(home, 'mjpeg_viewer.py')
    hw_bridge_script = os.path.join(here, 'amr_hardware_bridge.py')
    mission_script = os.path.join(here, 'real_mission_controller.py')
    default_params = os.path.join(here, 'driving_settings_pi.yaml')

    task = LaunchConfiguration('task')
    enable_drive = LaunchConfiguration('enable_drive')
    start_camera = LaunchConfiguration('start_camera')
    start_viewer = LaunchConfiguration('start_viewer')
    lane_width_px = LaunchConfiguration('lane_width_px')
    smooth_alpha = LaunchConfiguration('smooth_alpha')
    speed = LaunchConfiguration('speed')
    params_file = LaunchConfiguration('params_file')

    # Automatically enable two_lane_mode in teammate's lane_detector_node when task == 2
    two_lane_mode = PythonExpression(["'true' if '", task, "' == '2' else 'false'"])

    camera_proc = ExecuteProcess(
        cmd=['python3', '-u', cam_script],
        output='screen',
        name='v4l2_cam_pub',
        condition=IfCondition(start_camera),
    )

    viewer_proc = ExecuteProcess(
        cmd=['python3', '-u', viewer_script, '--topic', '/lane_debug_image'],
        output='screen',
        name='mjpeg_viewer',
        condition=IfCondition(start_viewer),
    )

    lane_detector_node = Node(
        package='amr_perception',
        executable='lane_detector_node',
        name='lane_detector_node',
        output='screen',
        parameters=[{
            'two_lane_mode': ParameterValue(two_lane_mode, value_type=bool),
            'lane_width_px': ParameterValue(lane_width_px, value_type=int),
            'smooth_alpha': ParameterValue(smooth_alpha, value_type=float),
        }],
    )

    hardware_bridge = ExecuteProcess(
        cmd=['python3', '-u', hw_bridge_script],
        output='screen',
        name='amr_hardware_bridge',
    )

    mission_controller = ExecuteProcess(
        cmd=[
            'python3',
            '-u',
            mission_script,
            '--ros-args',
            '--params-file',
            params_file,
            '-p',
            ['task:=', task],
            '-p',
            ['enable_drive:=', enable_drive],
            '-p',
            ['cruise_speed:=', speed],
        ],
        output='screen',
        name='real_mission_controller',
    )

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='1', choices=['1', '2']),
        DeclareLaunchArgument('enable_drive', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('start_camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_viewer', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('lane_width_px', default_value='600'),
        DeclareLaunchArgument('smooth_alpha', default_value='0.55'),
        DeclareLaunchArgument('speed', default_value='0.55'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        camera_proc,
        viewer_proc,
        lane_detector_node,
        hardware_bridge,
        mission_controller,
    ])
