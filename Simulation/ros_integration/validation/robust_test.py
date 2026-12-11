"""Run a complete mission in isolated Gazebo and record sensor and true poses."""
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

task = int(sys.argv[1])
cruise = float(sys.argv[2]) if len(sys.argv) > 2 else .4
switch_distance = float(sys.argv[3]) if len(sys.argv) > 3 else 1.20
folder = Path(__file__).resolve().parent
root = folder.parent
config = Path(sys.argv[4]).resolve() if len(sys.argv) > 4 else None
run_label = sys.argv[5] if len(sys.argv) > 5 else ''
scenario = sys.argv[6] if len(sys.argv) > 6 else 'nominal'
seed = int(sys.argv[7]) if len(sys.argv) > 7 else 42
tag = f'task{task}_adaptive_{cruise:.2f}_trigger_{switch_distance:.2f}' + (f'_{run_label}' if run_label else '')
os.environ['ROS_DOMAIN_ID'] = str(50 + os.getpid() % 100)
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['IGN_PARTITION'] = f'mission_test_{os.getpid()}'

import rclpy
from geometry_msgs.msg import Pose2D, Twist
from rosgraph_msgs.msg import Clock
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range, Image, Imu, LaserScan
from std_msgs.msg import Float32, Int32, String

processes, logs = [], []
def launch(name, args):
    log = (folder/f'{tag}_{name}.log').open('w')
    logs.append(log)
    proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(proc)
    return proc

def stop(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try: proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            try: proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()

rclpy.init()
node = Node('mission_test')
state = {'clock': None, 'error': math.nan, 'heading':math.nan, 'target':math.nan,
         'speed':math.nan, 'range':math.nan, 'mode':'waiting', 'switches':0,
         'x':math.nan, 'y':math.nan, 'cmd':Twist(), 'truth':None, 'cmd_rpm':math.nan, 'wheel_rpm':math.nan}
def clock_cb(msg): state['clock'] = msg.clock.sec+msg.clock.nanosec*1e-9
def pose_cb(msg): state.update(x=msg.x, y=msg.y)
subs = [node.create_subscription(Clock, '/clock', clock_cb, qos_profile_sensor_data),
        node.create_subscription(Pose2D,'/mission/pose',pose_cb,10),
        node.create_subscription(Float32,'/lane/error',lambda m:state.__setitem__('error',m.data),10),
        node.create_subscription(Float32,'/lane/fused_heading_error',lambda m:state.__setitem__('heading',m.data),10),
        node.create_subscription(Float32,'/lane/target_speed',lambda m:state.__setitem__('target',m.data),10),
        node.create_subscription(Float32,'/lane/measured_speed',lambda m:state.__setitem__('speed',m.data),10),
        node.create_subscription(Range,'/tof/range',lambda m:state.__setitem__('range',m.range),qos_profile_sensor_data),
        node.create_subscription(String,'/mission/status',lambda m:state.__setitem__('mode',m.data),10),
        node.create_subscription(Int32,'/mission/lane_switches',lambda m:state.__setitem__('switches',m.data),10),
        node.create_subscription(Twist,'/cmd_vel',lambda m:state.__setitem__('cmd',m),10),
        node.create_subscription(Float32,'/mission/commanded_peak_wheel_rpm',lambda m:state.__setitem__('cmd_rpm',m.data),10),
        node.create_subscription(Float32,'/mission/measured_peak_wheel_rpm',lambda m:state.__setitem__('wheel_rpm',m.data),10)]

def read_truth(proc):
    for line in proc.stdout:
        try:
            msg = json.loads(line)
            for p in msg.get('pose', []):
                if p.get('name') != 'amr': continue
                q, xyz = p.get('orientation',{}), p.get('position',{})
                x,y,z,w = [q.get(k, default) for k,default in [('x',0),('y',0),('z',0),('w',1)]]
                yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
                state['truth'] = (xyz.get('x',0),xyz.get('y',0),yaw)
        except (ValueError, TypeError):
            continue

def wait_for(condition, seconds=60):
    deadline=time.monotonic()+seconds
    while not condition():
        if time.monotonic()>=deadline: raise RuntimeError('Timed out waiting for mission')
        rclpy.spin_once(node,timeout_sec=.05)


# Fault injector runs only in this isolated ROS domain. Topics with noise
# are remapped for the DUT; ground truth always comes from Gazebo.
import random
import numpy as np
rng=random.Random(seed)
np_rng=np.random.default_rng(seed)
offset = {'offset_positive':.04,'offset_negative':-.04,'combined':.025}.get(scenario,0.)
yaw = math.radians({'heading_positive':12,'heading_negative':-12,'combined':8}.get(scenario,0.))
friction = {'low_friction':.35,'medium_friction':.60,'combined':.60}.get(scenario,1.)
camera_fault = scenario in ('camera_noise','dim_light','combined')
imu_fault = scenario in ('imu_noise_drift','combined')
scan_fault = scenario in ('tof_noise','tof_dropout','combined')
motor_fault = scenario in ('unequal_motors','combined')
remaps=[]
detector_remaps=[]
mission_started=None
if camera_fault:
    camera_pub=node.create_publisher(Image,'/robust/camera',qos_profile_sensor_data)
    def camera_cb(msg):
        if scenario in ('camera_noise','combined'):
            a=np.frombuffer(bytes(msg.data),dtype=np.uint8).astype(np.float32)
            a+=np_rng.normal(0,8,a.shape)
        else:
            a=np.frombuffer(bytes(msg.data),dtype=np.uint8).astype(np.float32)
        if scenario in ('dim_light','combined'):
            a=a*.60+8
        msg.data=np.clip(a,0,255).astype(np.uint8).tobytes()
        camera_pub.publish(msg)
    subs.append(node.create_subscription(Image,'/camera/image_raw',camera_cb,qos_profile_sensor_data))
    detector_remaps=['--ros-args','-r','/camera/image_raw:=/robust/camera']
if imu_fault:
    imu_pub=node.create_publisher(Imu,'/robust/imu',qos_profile_sensor_data)
    def imu_cb(msg):
        msg.angular_velocity.z += .015+rng.gauss(0,.01)
        imu_pub.publish(msg)
    subs.append(node.create_subscription(Imu,'/imu/data',imu_cb,qos_profile_sensor_data))
    remaps += ['-r','/imu/data:=/robust/imu']
if scan_fault:
    scan_pub=node.create_publisher(LaserScan,'/robust/scan',qos_profile_sensor_data)
    def scan_cb(msg):
        t=(state['clock']-mission_started) if mission_started is not None and state['clock'] is not None else -1.
        if scenario in ('tof_dropout','combined') and 3.0 <= t < 4.0:
            return
        if scenario in ('tof_noise','combined'):
            msg.ranges=[max(msg.range_min,min(msg.range_max,r+rng.gauss(0,.025))) if math.isfinite(r) else r for r in msg.ranges]
        scan_pub.publish(msg)
    subs.append(node.create_subscription(LaserScan,'/scan',scan_cb,qos_profile_sensor_data))
    remaps += ['-r','/scan:=/robust/scan']
if motor_fault:
    cmd_pub=node.create_publisher(Twist,'/cmd_vel',10)
    def cmd_cb(msg):
        left=(msg.linear.x-.104245*msg.angular.z)*.85
        right=msg.linear.x+.104245*msg.angular.z
        out=Twist()
        out.linear.x=(left+right)/2
        out.angular.z=(right-left)/.20849
        cmd_pub.publish(out)
    subs.append(node.create_subscription(Twist,'/robust/cmd',cmd_cb,10))
    remaps += ['-r','/cmd_vel:=/robust/cmd']

if scenario=='finish_capture':
    import cv2
    from cv_bridge import CvBridge
    bridge=CvBridge(); captured=set()
    def capture_cb(msg):
        if state['truth'] is None: return
        x=state['truth'][0]
        bin_x=int(x*10)
        if 85<=bin_x<=97 and bin_x not in captured:
            captured.add(bin_x)
            cv2.imwrite(str(folder/f'finish_capture_task{task}_{x:.3f}.png'),bridge.imgmsg_to_cv2(msg,'bgr8'))
    subs.append(node.create_subscription(Image,'/camera/image_raw',capture_cb,qos_profile_sensor_data))
rows=[]
try:
    launch('gazebo',['ros2','launch',str(folder/'robust_simulation.launch.py'),f'task:={task}','model:=cad','headless:=true',f'offset:={offset}',f'yaw:={yaw}',f'friction:={friction}'])
    launch('detector',[sys.executable,'-u',str(root/'lane_detector.py'),*detector_remaps])
    wait_for(lambda:state['clock'] is not None and math.isfinite(state['error']))
    truth_proc=subprocess.Popen(['ign','topic','-e','-t',f'/world/task{task}/dynamic_pose/info','--json-output'],stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,text=True,start_new_session=True)
    processes.append(truth_proc)
    threading.Thread(target=read_truth,args=(truth_proc,),daemon=True).start()
    wait_for(lambda:state['truth'] is not None,10)
    launch('controller',[sys.executable,'-u',str(root/'mission_controller.py'),'--ros-args',*(['--params-file',str(config)] if config else []),'-p',f'task:={task}','-p',f'cruise_speed:={cruise}','-p',f'switch_distance:={switch_distance}',*remaps])
    wait_for(lambda:abs(state['cmd'].linear.x)+abs(state['cmd'].angular.z)>1e-6,20)
    start=state['clock']; mission_started=start; last_mode=None; deadline=time.monotonic()+100
    end_since=None
    while True:
        if time.monotonic()>deadline or state['clock']-start>55:
            print('Mission timed out',flush=True); break
        rclpy.spin_once(node,timeout_sec=.03)
        t=state['clock']-start
        if state['mode'] != last_mode:
            print(f'{tag}: t={t:.2f}, {state["mode"]}, estimated x={state["x"]:.2f}, y={state["y"]:.3f}, range={state["range"]:.2f}',flush=True)
            last_mode=state['mode']
        if not rows or t-rows[-1][0]>=.05:
            truth=state['truth'] or (math.nan,)*3
            rows.append((t,state['mode'],state['switches'],state['x'],state['y'],*truth,state['error'],state['heading'],state['range'],state['target'],state['speed'],state['cmd'].linear.x,state['cmd'].angular.z,state['cmd_rpm'],state['wheel_rpm']))
        if state['mode'] in ('finished','blocked','incomplete'):
            if end_since is None: end_since=t
            if t-end_since>=.5: break
    print(f'{tag}: end mode {state["mode"]}, true pose {state["truth"]}, switches {state["switches"]}',flush=True)
finally:
    if rows:
        with (folder/f'{tag}.csv').open('w',newline='') as f:
            writer=csv.writer(f); writer.writerow(['sim_time_s','mode','switches','estimated_x_m','estimated_y_m','true_x_m','true_y_m','true_yaw_rad','lane_error','fused_heading_rad','range_m','target_speed_m_s','measured_speed_m_s','cmd_linear_m_s','cmd_angular_rad_s','cmd_peak_rpm','measured_peak_rpm']); writer.writerows(rows)
    for proc in reversed(processes): stop(proc)
    for log in logs: log.close()
    node.destroy_node()
    if rclpy.ok(): rclpy.shutdown()
