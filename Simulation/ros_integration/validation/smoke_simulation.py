"""Run the installed CAD model in an isolated Fortress/ROS session."""

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


task = sys.argv[1]
assert task in ('1', '2')
detail = sys.argv[2] if len(sys.argv) > 2 else None
mode = sys.argv[3] if len(sys.argv) > 3 else 'headless'
assert detail in (None, 'full', 'optimized')
assert mode in ('headless', 'gui')
run_id = f'task{task}' if detail is None else f'task{task}_{detail}_{mode}'
root = Path(__file__).resolve().parent
os.environ['ROS_DOMAIN_ID'] = str(50 + os.getpid() % 100)
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['IGN_PARTITION'] = f'amr_cad_smoke_{os.getpid()}'

import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, JointState, LaserScan


messages = {}
message_counts = {}
topics = {
    '/clock': Clock,
    '/camera/image_raw': Image,
    '/imu/data': Imu,
    '/scan': LaserScan,
    '/joint_states': JointState,
    '/odom': Odometry,
}


def stamp():
    clock = messages['/clock'].clock
    return clock.sec + clock.nanosec * 1e-9


def yaw(quaternion):
    return math.atan2(2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                      1 - 2 * (quaternion.y**2 + quaternion.z**2))


def joint_velocities():
    msg = messages['/joint_states']
    return dict(zip(msg.name, msg.velocity))


def snapshot():
    odom = messages['/odom']
    imu = messages['/imu/data']
    acceleration = imu.linear_acceleration
    return {
        'sim_time_s': stamp(),
        'wheel_velocity_rad_s': joint_velocities(),
        'odom_xy_m': [odom.pose.pose.position.x, odom.pose.pose.position.y],
        'odom_yaw_rad': yaw(odom.pose.pose.orientation),
        'odom_linear_m_s': odom.twist.twist.linear.x,
        'odom_angular_rad_s': odom.twist.twist.angular.z,
        'imu_yaw_rad': yaw(imu.orientation),
        'imu_acceleration_m_s2': [acceleration.x, acceleration.y, acceleration.z],
    }


def publish(linear=0., angular=0.):
    cmd = Twist()
    cmd.linear.x = linear
    cmd.angular.z = angular
    publisher.publish(cmd)


def refresh_messages():
    # CLI pose queries block this ROS node while Gazebo continues advancing.
    # Refresh the clock and other subscriptions before starting a timed test.
    deadline = time.monotonic() + 0.25
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)


def drive(sim_seconds, linear=0., angular=0., timeout=50.):
    publish(linear, angular)
    refresh_messages()
    initial = stamp()
    deadline = time.monotonic() + timeout
    next_command = 0.
    while stamp() - initial < sim_seconds:
        if time.monotonic() >= deadline or launch.poll() is not None:
            raise RuntimeError('Simulation did not advance during drive test')
        if time.monotonic() >= next_command:
            publish(linear, angular)
            next_command = time.monotonic() + 0.1
        rclpy.spin_once(node, timeout_sec=0.05)
    return snapshot()


def benchmark_forward(wall_seconds=8.):
    refresh_messages()
    initial_sim = stamp()
    initial_wall = time.monotonic()
    initial_counts = message_counts.copy()
    next_command = 0.
    while time.monotonic() - initial_wall < wall_seconds:
        if launch.poll() is not None:
            raise RuntimeError('Gazebo exited during performance measurement')
        if time.monotonic() >= next_command:
            publish(0.2, 0.)
            next_command = time.monotonic() + 0.1
        rclpy.spin_once(node, timeout_sec=0.05)
    result = snapshot()
    elapsed_wall = time.monotonic() - initial_wall
    elapsed_sim = result['sim_time_s'] - initial_sim
    return result, {
        'wall_seconds': elapsed_wall,
        'simulated_seconds': elapsed_sim,
        'real_time_factor': elapsed_sim / elapsed_wall,
        'camera_frames_per_wall_second': (message_counts.get('/camera/image_raw', 0) - initial_counts.get('/camera/image_raw', 0)) / elapsed_wall,
        'lidar_messages_per_wall_second': (message_counts.get('/scan', 0) - initial_counts.get('/scan', 0)) / elapsed_wall,
    }


def gazebo_pose():
    try:
        result = subprocess.run(['ign', 'model', '-m', 'amr', '-p'], capture_output=True, text=True, timeout=10)
        return result.stdout.strip() if result.returncode == 0 else result.stderr.strip()
    except subprocess.TimeoutExpired:
        return 'Gazebo model pose query timed out'


def receive(name, message):
    messages[name] = message
    message_counts[name] = message_counts.get(name, 0) + 1


log_path = root / f'{run_id}_launch.log'
with log_path.open('w', encoding='utf-8') as log:
    launch_args = ['ros2', 'launch', 'amr_gazebo', 'simulation.launch.py', f'task:={task}', 'model:=cad', f'headless:={str(mode == "headless").lower()}']
    if detail is not None:
        launch_args.append(f'mesh_detail:={detail}')
    launch = subprocess.Popen(
        launch_args,
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
    )
    rclpy.init()
    node = rclpy.create_node(f'cad_smoke_task{task}')
    subs = [node.create_subscription(msg_type, topic, lambda msg, name=topic: receive(name, msg), qos_profile_sensor_data)
            for topic, msg_type in topics.items()]
    publisher = node.create_publisher(Twist, '/cmd_vel', 10)
    try:
        if mode == 'gui':
            deadline = time.monotonic() + 40
            while time.monotonic() < deadline:
                response = subprocess.run(['ign', 'service', '-s', f'/world/task{task}/control', '--reqtype', 'ignition.msgs.WorldControl', '--reptype', 'ignition.msgs.Boolean', '--timeout', '1000', '--req', 'pause: false'], capture_output=True, text=True, timeout=5)
                if response.returncode == 0 and 'data: true' in response.stdout:
                    break
                if launch.poll() is not None:
                    raise RuntimeError('GUI launch exited before unpausing')
                time.sleep(0.5)
            else:
                raise RuntimeError('Unable to unpause GUI test world')
        deadline = time.monotonic() + 95
        while set(messages) != set(topics) or publisher.get_subscription_count() == 0:
            if time.monotonic() >= deadline or launch.poll() is not None:
                missing = set(topics) - set(messages)
                raise RuntimeError(f'Launch did not produce all topics. Missing: {sorted(missing)}; log: {log_path}')
            rclpy.spin_once(node, timeout_sec=0.1)

        stationary = drive(0.6)
        camera = messages['/camera/image_raw']
        scan = messages['/scan']
        imu = messages['/imu/data']
        accel = stationary['imu_acceleration_m_s2']
        assert camera.width == 320 and camera.height == 240
        assert len(camera.data) >= 320 * 240 * 3 and max(camera.data) - min(camera.data) > 10
        assert len(scan.ranges) == 13
        assert 8.5 < math.sqrt(sum(v*v for v in accel)) < 11.0
        assert {'left_wheel_joint', 'right_wheel_joint'} <= set(joint_velocities())
        assert messages['/odom'].header.frame_id == 'odom'
        assert messages['/odom'].child_frame_id == 'base_footprint'

        report = {
            'task': task,
            'topics_received': sorted(messages),
            'camera': {'width': camera.width, 'height': camera.height, 'encoding': camera.encoding},
            'scan': {'samples': len(scan.ranges), 'finite_returns': sum(math.isfinite(v) for v in scan.ranges),
                     'center_range_m': float(scan.ranges[len(scan.ranges)//2]) if math.isfinite(scan.ranges[len(scan.ranges)//2]) else None},
            'stationary': stationary,
            'stationary_gazebo_pose': gazebo_pose(),
        }
        if camera.encoding in ('rgb8', 'bgr8') and camera.step == camera.width * 3:
            pixels = bytes(camera.data)
            if camera.encoding == 'bgr8':
                swapped = bytearray(pixels)
                swapped[0::3], swapped[2::3] = swapped[2::3], swapped[0::3]
                pixels = bytes(swapped)
            (root / f'{run_id}_camera.ppm').write_bytes(f'P6\n{camera.width} {camera.height}\n255\n'.encode() + pixels)
        print(f'Task {task}: all ROS topics received, camera {camera.width}x{camera.height}, LiDAR {len(scan.ranges)} samples', flush=True)

        if task == '1':
            if detail is None:
                forward = drive(0.9, linear=0.2)
            else:
                forward, performance = benchmark_forward()
                report['mesh_detail'] = detail
                report['mode'] = mode
                report['performance'] = performance
                print(f'{detail} {mode}: {performance["real_time_factor"]:.3f} real-time factor', flush=True)
            expected = 0.2 / 0.034
            for side in ('left', 'right'):
                measured = forward['wheel_velocity_rad_s'][side + '_wheel_joint']
                assert abs(measured - expected) < 0.5, (side, measured, expected)
            assert forward['odom_xy_m'][0] - stationary['odom_xy_m'][0] > 0.10
            drive(0.3)
            report['forward'] = forward
            report['forward_gazebo_pose'] = gazebo_pose()
            print('Forward wheel velocities:', forward['wheel_velocity_rad_s'], flush=True)

            turn = drive(0.9, angular=0.5)
            expected = 0.5 * 0.20849 / (2 * 0.034)
            assert abs(turn['wheel_velocity_rad_s']['left_wheel_joint'] + expected) < 0.3
            assert abs(turn['wheel_velocity_rad_s']['right_wheel_joint'] - expected) < 0.3
            assert turn['odom_yaw_rad'] - forward['odom_yaw_rad'] > 0.20, (forward, turn)
            drive(0.3)
            report['turn'] = turn
            report['turn_gazebo_pose'] = gazebo_pose()
            print('Turning wheel velocities:', turn['wheel_velocity_rad_s'], flush=True)
        else:
            # The first obstacle is outside the physical ToF's 2 m range at spawn.
            center = report['scan']['center_range_m']
            assert center is None or center >= 1.99, center
            print('Task 2 initial ToF center beam:', center, flush=True)

        (root / f'{run_id}_smoke.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
        print(f'Task {task} smoke test passed', flush=True)
    finally:
        try:
            publish()
            node.destroy_node()
            rclpy.shutdown()
        finally:
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
                try:
                    launch.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGTERM)
                    try:
                        launch.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        os.killpg(launch.pid, signal.SIGKILL)
                        launch.wait()
