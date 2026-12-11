import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):

    # =================================
    # SIMULATION PARAMETERS
    # =================================

    task = LaunchConfiguration("task").perform(context)
    model = LaunchConfiguration("model").perform(context)
    mesh_detail = LaunchConfiguration("mesh_detail").perform(context)
    headless = LaunchConfiguration("headless").perform(context) == "true"

    if task not in ["1", "2"]:
        raise ValueError("Task must be 1 or 2")
    if model not in ["simple", "cad"]:
        raise ValueError("Model must be simple or cad")

    world_name = f"task{task}"

    spawn_x = "0.2"
    spawn_y = str((0.0 if task == "1" else -0.2) + float(LaunchConfiguration("offset").perform(context)))
    spawn_yaw = LaunchConfiguration("yaw").perform(context)
    friction = LaunchConfiguration("friction").perform(context)
    spawn_z = "0.01"

    # =================================
    # PACKAGE PATHS
    # =================================

    description_path = get_package_share_directory(
        "amr_description"
    )

    gazebo_path = get_package_share_directory(
        "amr_gazebo"
    )

    xacro_file = os.path.join(
        description_path,
        "urdf",
        "amr_cad.urdf.xacro" if model == "cad" else "amr.urdf.xacro"
    )

    world_file = os.path.join(
        gazebo_path,
        "worlds",
        world_name + ".sdf"
    )

    # =================================
    # GENERATE ROBOT DESCRIPTION
    # =================================

    mappings = {}
    if model == "cad":
        mesh_folder = "cad_optimized" if mesh_detail == "optimized" else "cad"
        mappings["mesh_root"] = f"package://amr_description/meshes/{mesh_folder}"

    robot_description = xacro.process_file(xacro_file, mappings=mappings).toxml()
    if friction != "1.0":
        import xml.etree.ElementTree as ET
        root = ET.fromstring(robot_description)
        for gazebo in root.findall("gazebo"):
            if gazebo.get("reference") in ("left_wheel_link", "right_wheel_link"):
                for tag in ("mu1","mu2"):
                    gazebo.find(tag).text = friction
        robot_description = ET.tostring(root, encoding="unicode")

    # =================================
    # START GAZEBO
    # =================================

    resource_paths = [os.path.dirname(description_path)]
    existing_resources = os.environ.get("IGN_GAZEBO_RESOURCE_PATH")
    if existing_resources:
        resource_paths.append(existing_resources)

    gazebo_cmd = ["ign", "gazebo", "-v", "3"]
    if headless:
        gazebo_cmd += ["-s", "-r", "--headless-rendering"]
    gazebo_cmd.append(world_file)

    gazebo = ExecuteProcess(
        cmd=gazebo_cmd,
        additional_env={
            "LIBGL_ALWAYS_SOFTWARE": "1",
            "IGN_GAZEBO_RESOURCE_PATH": os.pathsep.join(resource_paths),
        },
        output="screen"
    )

    # =================================
    # ROBOT STATE PUBLISHER
    # =================================

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True
        }],
        output="screen"
    )

    # =================================
    # SPAWN ROBOT
    # Wait until Gazebo is ready
    # =================================

    spawn_robot = ExecuteProcess(
        cmd=[
            "bash", "-c",
            '''
            for i in $(seq 1 60); do
                if ign service -l | grep -Fxq "/world/$1/create"; then
                    exec ros2 run ros_gz_sim create \
                        -world "$1" \
                        -name amr \
                        -topic /robot_description \
                        -x "$2" \
                        -y "$3" \
                        -z "$4" -Y "$5"
                fi
                sleep 1
            done

            echo "ERROR: Gazebo world is not ready"
            exit 1
            ''',
            "_",
            world_name,
            spawn_x,
            spawn_y,
            spawn_z,
            spawn_yaw
        ],
        output="screen"
    )

    # =================================
    # ROS2 - GAZEBO BRIDGE
    # =================================

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="amr_bridge",
        arguments=[
            "/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image",

            "/imu/data@sensor_msgs/msg/Imu[ignition.msgs.IMU",

            "/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan",

            "/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model",

            "/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",

            "/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry",

            "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock"
        ],
        output="screen"
    )

    return [
        gazebo,
        robot_state_publisher,
        spawn_robot,
        bridge
    ]


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            "task",
            default_value="1",
            description="Select Task 1 or Task 2",
            choices=["1", "2"],
        ),

        DeclareLaunchArgument(
            "model",
            default_value="simple",
            description="Select the original or CAD-based vehicle",
            choices=["simple", "cad"],
        ),

        DeclareLaunchArgument(
            "mesh_detail",
            default_value="optimized",
            description="CAD visual detail level (physics is identical)",
            choices=["optimized", "full"],
        ),

        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="Run the server with headless sensor rendering",
            choices=["true", "false"],
        ),

        DeclareLaunchArgument("offset", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("friction", default_value="1.0"),
        OpaqueFunction(function=launch_setup)

    ])
