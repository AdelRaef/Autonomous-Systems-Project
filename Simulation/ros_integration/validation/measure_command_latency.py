"""Measure one-shot CLI initiation and persistent ROS command response."""

import json
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import threading
import time


model = sys.argv[1]
assert model in ('simple', 'cad')
root = Path(__file__).resolve().parent
os.environ['ROS_DOMAIN_ID'] = str(50 + os.getpid() % 100)
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['IGN_PARTITION'] = f'amr_latency_{os.getpid()}'
os.environ['PYTHONUNBUFFERED'] = '1'

import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState, LaserScan


latest = {}
active_trial = None
expected_speed = 0.2 / (0.034 if model == 'cad' else 0.0325)


def sim_time():
    msg = latest.get('clock')
    return None if msg is None else msg.clock.sec + msg.clock.nanosec * 1e-9


def wheel_speeds(msg):
    by_name = dict(zip(msg.name, msg.velocity))
    return [by_name.get(f'{side}_wheel_joint', 0.) for side in ('left', 'right')]


def receive_joint(msg):
    global active_trial
    latest['joints'] = msg
    if active_trial is not None and 'wheel_response_wall' not in active_trial:
        if all(value >= 0.9 * expected_speed for value in wheel_speeds(msg)):
            active_trial['wheel_response_wall'] = time.perf_counter()
            active_trial['wheel_response_sim'] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            active_trial['wheel_speeds_rad_s'] = wheel_speeds(msg)


def spin_for(seconds):
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        rclpy.spin_once(node, timeout_sec=0.01)


def wait_for(condition, timeout, reason):
    end = time.perf_counter() + timeout
    while not condition():
        if time.perf_counter() >= end or launch.poll() is not None:
            raise RuntimeError(reason)
        rclpy.spin_once(node, timeout_sec=0.02)


def command(value):
    msg = Twist()
    msg.linear.x = value
    publisher.publish(msg)


def stop_robot():
    command(0.)
    spin_for(0.1)
    command(0.)
    wait_for(lambda: 'joints' in latest and all(abs(v) < 0.05 for v in wheel_speeds(latest['joints'])), 8, 'Wheels failed to stop')
    spin_for(0.15)


def persistent_trial():
    global active_trial
    stop_robot()
    trial = {'publish_wall': time.perf_counter(), 'publish_sim': sim_time()}
    active_trial = trial
    command(0.2)
    wait_for(lambda: 'wheel_response_wall' in trial, 8, 'Persistent command did not move wheels')
    active_trial = None
    stop_robot()
    return {
        'publish_to_wheels_ms': 1000 * (trial['wheel_response_wall'] - trial['publish_wall']),
        'approx_response_sim_ms': 1000 * (trial['wheel_response_sim'] - trial['publish_sim']),
        'wheel_speeds_rad_s': trial['wheel_speeds_rad_s'],
    }


def cli_trial():
    global active_trial
    stop_robot()
    trial = {'cli_start_wall': time.perf_counter()}
    active_trial = trial
    proc = subprocess.Popen([
        'ros2', 'topic', 'pub', '--once', '/cmd_vel', 'geometry_msgs/msg/Twist',
        '{linear: {x: 0.2}, angular: {z: 0.0}}',
    ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    lines = []

    def read_output():
        for line in proc.stdout:
            lines.append(line.rstrip())
            if 'publishing #1:' in line and 'publish_wall' not in trial:
                trial['publish_wall'] = time.perf_counter()
                trial['publish_sim'] = sim_time()

    reader = threading.Thread(target=read_output, daemon=True)
    reader.start()
    try:
        wait_for(lambda: 'wheel_response_wall' in trial and 'publish_wall' in trial, 12, 'One-shot CLI command did not produce a wheel response')
    finally:
        active_trial = None
        if proc.poll() is None:
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                proc.terminate()
                proc.wait(timeout=4)
        reader.join(timeout=1)
        stop_robot()

    assert proc.returncode == 0, lines
    return {
        'startup_and_discovery_ms': 1000 * (trial['publish_wall'] - trial['cli_start_wall']),
        'printed_publish_to_wheels_ms': 1000 * (trial['wheel_response_wall'] - trial['publish_wall']),
        'total_cli_to_wheels_ms': 1000 * (trial['wheel_response_wall'] - trial['cli_start_wall']),
        'wheel_speeds_rad_s': trial['wheel_speeds_rad_s'],
        'cli_output': lines,
    }


with (root / f'latency_{model}_launch.log').open('w', encoding='utf-8') as log:
    launch = subprocess.Popen([
        'ros2', 'launch', 'amr_gazebo', 'simulation.launch.py', 'task:=1',
        f'model:={model}', 'mesh_detail:=optimized', 'headless:=true',
    ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node(f'latency_test_{model}')
    subs = [
        node.create_subscription(Clock, '/clock', lambda msg: latest.__setitem__('clock', msg), qos_profile_sensor_data),
        node.create_subscription(JointState, '/joint_states', receive_joint, qos_profile_sensor_data),
        node.create_subscription(Image, '/camera/image_raw', lambda msg: latest.__setitem__('camera', True), qos_profile_sensor_data),
        node.create_subscription(LaserScan, '/scan', lambda msg: latest.__setitem__('scan', True), qos_profile_sensor_data),
    ]
    publisher = node.create_publisher(Twist, '/cmd_vel', 10)
    try:
        wait_for(lambda: {'clock', 'joints', 'camera', 'scan'} <= set(latest) and publisher.get_subscription_count() > 0,
                 70, 'Simulation or sensor topics did not start')
        stop_robot()
        start_wall, start_sim = time.perf_counter(), sim_time()
        spin_for(3)
        rtf = (sim_time() - start_sim) / (time.perf_counter() - start_wall)
        print(f'{model}: real-time factor {rtf:.3f}', flush=True)

        persistent = []
        for i in range(5):
            result = persistent_trial()
            persistent.append(result)
            print(f'{model} persistent {i+1}: {result["publish_to_wheels_ms"]:.1f} ms', flush=True)
        cli = []
        for i in range(3):
            result = cli_trial()
            cli.append(result)
            print(f'{model} CLI {i+1}: startup {result["startup_and_discovery_ms"]:.0f} ms, response {result["printed_publish_to_wheels_ms"]:.1f} ms', flush=True)

        report = {
            'model': model,
            'mode': 'headless (software rendering, camera and LiDAR active)',
            'real_time_factor': rtf,
            'persistent_trials': persistent,
            'cli_trials': cli,
            'median_persistent_response_ms': statistics.median(x['publish_to_wheels_ms'] for x in persistent),
            'median_cli_startup_ms': statistics.median(x['startup_and_discovery_ms'] for x in cli),
            'median_cli_response_ms': statistics.median(x['printed_publish_to_wheels_ms'] for x in cli),
            'median_total_cli_to_wheels_ms': statistics.median(x['total_cli_to_wheels_ms'] for x in cli),
        }
        (root / f'latency_{model}.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    finally:
        try:
            command(0.)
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
