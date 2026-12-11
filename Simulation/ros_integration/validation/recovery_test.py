"""Isolated end-to-end test using the actual detector and follower nodes."""
import csv
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

angle = float(sys.argv[1])
folder = Path(__file__).resolve().parent
root = folder.parent
mode = sys.argv[2] if len(sys.argv)>2 else 'p'
assert mode in ('p','imu','speed')
tag = (mode+'_' if mode != 'p' else '') + ('left' if angle > 0 else 'right' if angle < 0 else 'center')
os.environ['ROS_DOMAIN_ID'] = str(50 + os.getpid() % 100)
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['IGN_PARTITION'] = f'lane_recovery_{os.getpid()}'

import rclpy
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32

processes = []
logs = []
def launch(name, args):
    log = (folder / f'recovery_{tag}_{name}.log').open('w')
    logs.append(log)
    proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(proc)
    return proc

def stop(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=5)

rclpy.init()
node = Node('recovery_test')
state = {'clock': None, 'error': math.nan, 'error_time': -math.inf, 'cmd': Twist(), 'started': False,
         'target': math.nan, 'speed': math.nan, 'heading': math.nan}
def clock_cb(msg):
    state['clock'] = msg.clock.sec + msg.clock.nanosec*1e-9
def error_cb(msg):
    state['error'] = msg.data
    state['error_time'] = time.monotonic()
def cmd_cb(msg):
    state['cmd'] = msg
    if abs(msg.linear.x) + abs(msg.angular.z) > 1e-6:
        state['started'] = True
subs = [node.create_subscription(Clock, '/clock', clock_cb, qos_profile_sensor_data),
        node.create_subscription(Float32, '/lane/error', error_cb, 10),
        node.create_subscription(Twist, '/cmd_vel', cmd_cb, 10),
        node.create_subscription(Float32, '/lane/target_speed', lambda msg: state.__setitem__('target', msg.data), 10),
        node.create_subscription(Float32, '/lane/measured_speed', lambda msg: state.__setitem__('speed', msg.data), 10),
        node.create_subscription(Float32, '/lane/fused_heading_error', lambda msg: state.__setitem__('heading', msg.data), 10)]
def wait_for(condition, seconds=60):
    deadline = time.monotonic() + seconds
    while not condition():
        assert time.monotonic() < deadline, 'Timed out'
        rclpy.spin_once(node, timeout_sec=.1)
def spin_wall(seconds):
    end = time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(node, timeout_sec=.05)

def pose():
    result = subprocess.run(['ign','model','-m','amr','-p'], capture_output=True, text=True, timeout=10)
    return result.stdout.strip()

try:
    launch('gazebo', ['ros2','launch','amr_gazebo','simulation.launch.py','task:=1','model:=cad','headless:=true'])
    launch('detector', [sys.executable, '-u', str(root/'lane_detector.py')])
    wait_for(lambda: state['clock'] is not None and math.isfinite(state['error']))
    theta = math.radians(angle)
    request = f'name: "amr", position: {{x: 0.4, y: 0, z: 0.01}}, orientation: {{z: {math.sin(theta/2)}, w: {math.cos(theta/2)}}}'
    result = subprocess.run(['ign','service','-s','/world/task1/set_pose','--reqtype','ignition.msgs.Pose','--reptype','ignition.msgs.Boolean','--timeout','3000','--req',request], capture_output=True,text=True,timeout=8)
    assert 'data: true' in result.stdout, result.stdout+result.stderr
    spin_wall(1.0)
    assert abs(state['error']) > .1 if angle else abs(state['error']) < .1, state
    initial_pose = pose()
    spin_wall(.2)
    print(tag, 'initial error',state['error'], '\n', initial_pose, flush=True)
    filename = {'p':'lane_follower.py','imu':'lane_follower_imu.py','speed':'lane_follower_speed.py'}[mode]
    follower = launch('controller', [sys.executable,'-u',str(root/filename)])
    wait_for(lambda: state['started'], 10)
    start = state['clock']; rows = []; deadline = time.monotonic()+85
    while state['clock']-start < 20:
        assert time.monotonic()<deadline, 'Simulation too slow'
        rclpy.spin_once(node,timeout_sec=.05)
        t=state['clock']-start
        if not rows or t-rows[-1][0]>=.05:
            valid=time.monotonic()-state['error_time']<.6
            rows.append((t, state['error'] if valid else math.nan, state['cmd'].linear.x, state['cmd'].angular.z, state['target'],state['speed'],state['heading']))
    stop(follower)
    final_pose = pose()
    with (folder/f'recovery_{tag}.csv').open('w', newline='') as f:
        writer=csv.writer(f); writer.writerow(['sim_time_s','normalized_error','linear_m_s','angular_rad_s','target_speed_m_s','measured_speed_m_s','fused_heading_rad']); writer.writerows(rows)
    (folder/f'recovery_{tag}_poses.txt').write_text(initial_pose+'\n\n'+final_pose+'\n')
    print(tag, 'final error',rows[-1][1], '\n', final_pose, flush=True)
finally:
    for proc in reversed(processes): stop(proc)
    for log in logs: log.close()
    node.destroy_node()
    if rclpy.ok(): rclpy.shutdown()
