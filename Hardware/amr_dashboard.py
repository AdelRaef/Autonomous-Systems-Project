#!/usr/bin/env python3
"""Live terminal dashboard for the Raspberry Pi AMR (ROS 2 Jazzy).

Displays all live sensor & mission feedback cleanly in front of you in Terminal 2:
  - Mission status, pose (x, y, heading), lane switches, completion time
  - Camera lane error & detection status + browser camera URL
  - ToF (0x29) obstacle distance (cm & m) + trigger status
  - IMU (0x68) yaw rate (deg/s) & Accel Z (m/s^2)
  - Wheel encoders (0x34) left/right speed & RPM + commanded /cmd_vel

Keyboard controls right inside the dashboard:
  [a]     -> ARM / Start driving   (enable_drive = true)
  [SPACE] or [s] -> STOP immediately (enable_drive = false)
  [q] or Ctrl+C  -> Quit dashboard (disarms first if armed)
"""

import math
import select
import socket
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Pose2D, Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, Range
from std_msgs.msg import Bool, Float32, Int32, String
from std_srvs.srv import Trigger


WHEEL_RADIUS_M = 0.065  # 130 mm wheels


def _detect_local_ip() -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('8.8.8.8', 80))
            return s.getsockname()[0]
    except OSError:
        return '<PI_IP>'


class AMRDashboard(Node):
    def __init__(self):
        super().__init__('amr_dashboard')
        self.pi_ip = _detect_local_ip()
        self.status = '---'
        self.pose = (0.0, 0.0, 0.0)
        self.start_origin = None       # Captured at startup or when pressing [r] (chosen starting point)
        self.switches = 0
        self.completion_time = math.nan
        self.target_lane = '---'

        self.lane_err = math.nan
        self.lane_detected = False
        self.lane_time = -math.inf

        self.tof_range = math.nan
        self.tof_time = -math.inf

        self.gyro_z = math.nan
        self.accel_z = math.nan
        self.imu_yaw_rad = 0.0
        self.imu_prev_stamp = None
        self.imu_prev_gz = 0.0
        self.imu_time = -math.inf

        self.left_rad_s = math.nan
        self.right_rad_s = math.nan
        self.enc_time = -math.inf

        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.cmd_time = -math.inf
        self.cruise_speed = 0.55
        self._speed_synced = False

        self.last_action = 'Ready (press [a] ARM, [SPACE] STOP, [+]/[-] SPEED)'

        # Subscribers (read-only telemetry — never competes on /cmd_vel)
        self.create_subscription(String, '/mission/status', self._on_status, 10)
        self.create_subscription(Pose2D, '/mission/pose', self._on_pose, 10)
        self.create_subscription(Int32, '/mission/lane_switches', self._on_switches, 10)
        self.create_subscription(Float32, '/mission/completion_time', self._on_time, 10)
        self.create_subscription(String, '/target_lane', self._on_target_lane, 10)

        self.create_subscription(Float32, '/lane_error', self._on_lane_err, 10)
        self.create_subscription(Bool, '/lane_detected', self._on_lane_det, 10)

        self.create_subscription(Range, '/tof/range', self._on_tof, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self._on_enc, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)

        # Service clients to arm/disarm, change speed, and reset pose+yaw in /real_mission_controller
        self.param_client = self.create_client(SetParameters, '/real_mission_controller/set_parameters')
        self.get_param_client = self.create_client(GetParameters, '/real_mission_controller/get_parameters')
        self.reset_client = self.create_client(Trigger, '/real_mission_controller/reset_run')

    def _on_status(self, msg: String):
        self.status = msg.data

    def _on_pose(self, msg: Pose2D):
        self.pose = (msg.x, msg.y, msg.theta)
        if self.start_origin is None:
            self.start_origin = (msg.x, msg.y, msg.theta)

    def _on_switches(self, msg: Int32):
        self.switches = int(msg.data)

    def _on_time(self, msg: Float32):
        self.completion_time = float(msg.data)

    def _on_target_lane(self, msg: String):
        self.target_lane = msg.data

    def _on_lane_err(self, msg: Float32):
        self.lane_err = float(msg.data)
        self.lane_time = time.monotonic()

    def _on_lane_det(self, msg: Bool):
        self.lane_detected = bool(msg.data)

    def _on_tof(self, msg: Range):
        self.tof_range = float(msg.range)
        self.tof_time = time.monotonic()

    def _on_imu(self, msg: Imu):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        gz = float(msg.angular_velocity.z)
        if math.isfinite(gz):
            if self.imu_prev_stamp is not None:
                dt = stamp - self.imu_prev_stamp
                if 0.0 < dt < 0.3:
                    self.imu_yaw_rad += 0.5 * (self.imu_prev_gz + gz) * dt
            self.imu_prev_stamp = stamp
            self.imu_prev_gz = gz
        self.gyro_z = gz
        self.accel_z = float(msg.linear_acceleration.z)
        self.imu_time = time.monotonic()

    def reset_yaw_angle(self) -> None:
        self.imu_yaw_rad = 0.0
        self.start_origin = None  # Next /mission/pose after reset becomes your new (0, 0, 0) start point
        if self.reset_client.service_is_ready():
            future = self.reset_client.call_async(Trigger.Request())
            future.add_done_callback(lambda _f: setattr(self, 'start_origin', None))
            self.last_action = 'START POINT SET: (X=0.00 m, Y=0.000 m, Heading=0.0 deg)!'
        else:
            self.start_origin = self.pose
            self.last_action = 'Dashboard origin & yaw set to (0, 0, 0) (controller unavailable)'

    def _on_enc(self, msg: JointState):
        vels = dict(zip(msg.name, msg.velocity))
        self.left_rad_s = float(vels.get('left_wheel_joint', math.nan))
        self.right_rad_s = float(vels.get('right_wheel_joint', math.nan))
        self.enc_time = time.monotonic()

    def _on_cmd(self, msg: Twist):
        self.cmd_v = float(msg.linear.x)
        self.cmd_w = float(msg.angular.z)
        self.cmd_time = time.monotonic()

    def sync_speed_from_controller(self) -> None:
        if self._speed_synced or not self.get_param_client.service_is_ready():
            return
        self._speed_synced = True
        req = GetParameters.Request(names=['cruise_speed'])
        future = self.get_param_client.call_async(req)

        def _done(fut):
            try:
                res = fut.result()
                if res and res.values and res.values[0].type == ParameterType.PARAMETER_DOUBLE:
                    self.cruise_speed = float(res.values[0].double_value)
            except Exception:
                pass

        future.add_done_callback(_done)

    def adjust_speed(self, delta: float) -> None:
        if not self.param_client.service_is_ready():
            self.last_action = 'ERROR: /real_mission_controller not found!'
            return
        self.cruise_speed = round(max(0.20, min(1.70, self.cruise_speed + delta)), 2)
        req = SetParameters.Request()
        req.parameters = [
            Parameter(
                name='cruise_speed',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(self.cruise_speed)),
            )
        ]
        self.param_client.call_async(req)
        self.last_action = f'CRUISE SPEED SET TO {self.cruise_speed:.2f} m/s'

    def set_drive(self, enabled: bool) -> None:
        if not self.param_client.service_is_ready():
            self.last_action = 'ERROR: /real_mission_controller not found!'
            return
        req = SetParameters.Request()
        req.parameters = [
            Parameter(
                name='enable_drive',
                value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=enabled),
            )
        ]
        self.param_client.call_async(req)
        self.last_action = 'ARMED (driving enabled!)' if enabled else 'STOPPED (disarmed)'

    def render(self) -> str:
        now = time.monotonic()

        def age_tag(t: float, limit: float) -> str:
            if not math.isfinite(t):
                return 'NO DATA'
            return 'OK' if (now - t) < limit else 'STALE'

        # ToF formatting
        if age_tag(self.tof_time, 0.8) != 'OK' or math.isnan(self.tof_range):
            tof_str = f'NO DATA ({age_tag(self.tof_time, 0.8)})'
        elif math.isinf(self.tof_range) and self.tof_range > 0:
            tof_str = 'CLEAR (> max range)'
        elif math.isinf(self.tof_range):
            tof_str = 'TOO CLOSE (< 3 cm) [ESTOP!]'
        else:
            cm = self.tof_range * 100.0
            flag = ' [ESTOP!]' if self.tof_range <= 0.20 else (' [SWITCH <=60cm]' if self.tof_range <= 0.60 else (' [SLOW <=95cm]' if self.tof_range <= 0.95 else ''))
            tof_str = f'{cm:5.1f} cm  ({self.tof_range:.3f} m){flag}'

        # Camera formatting
        if age_tag(self.lane_time, 0.8) != 'OK':
            cam_str = f'NO DATA ({age_tag(self.lane_time, 0.8)})'
        else:
            det = 'DETECTED' if self.lane_detected else 'LOST'
            cam_str = f'{det:8s} | err = {self.lane_err:+.3f} | target_lane = {self.target_lane}'

        # IMU formatting (shows live yaw angle + yaw rate + accel Z)
        if age_tag(self.imu_time, 0.5) != 'OK' or not math.isfinite(self.gyro_z):
            imu_str = f'NO DATA ({age_tag(self.imu_time, 0.5)})'
        else:
            imu_str = (
                f'yaw = {math.degrees(self.imu_yaw_rad):+6.1f} deg | '
                f'rate = {math.degrees(self.gyro_z):+6.1f} deg/s | '
                f'accel_z = {self.accel_z:+.2f} m/s^2'
            )

        # Encoders formatting
        if age_tag(self.enc_time, 0.5) != 'OK' or not math.isfinite(self.left_rad_s):
            enc_str = f'NO DATA ({age_tag(self.enc_time, 0.5)})'
        else:
            vl = self.left_rad_s * WHEEL_RADIUS_M
            vr = self.right_rad_s * WHEEL_RADIUS_M
            rpm_l = self.left_rad_s * 60.0 / (2.0 * math.pi)
            rpm_r = self.right_rad_s * 60.0 / (2.0 * math.pi)
            enc_str = f'L: {vl:+.2f} m/s ({rpm_l:+5.0f} RPM) | R: {vr:+.2f} m/s ({rpm_r:+5.0f} RPM)'

        # Commanded /cmd_vel
        cmd_str = f'v = {self.cmd_v:+.2f} m/s | w = {self.cmd_w:+.2f} rad/s ({age_tag(self.cmd_time, 0.8)})'

        x, y, th = self.pose
        ox, oy, oth = self.start_origin if self.start_origin is not None else (0.0, 0.0, 0.0)
        # Rotate (x - ox, y - oy) into the chosen starting point's frame so Start = (0, 0, 0)
        dx_w = x - ox
        dy_w = y - oy
        c_o, s_o = math.cos(-oth), math.sin(-oth)
        abs_x = dx_w * c_o - dy_w * s_o
        abs_y = dx_w * s_o + dy_w * c_o
        abs_th = math.atan2(math.sin(th - oth), math.cos(th - oth))
        abs_dist = math.hypot(abs_x, abs_y)
        done_str = f' | Done in {self.completion_time:.2f} s' if math.isfinite(self.completion_time) else ''

        lines = [
            '========================================================================',
            '               AMR LIVE SENSOR & MISSION DASHBOARD',
            '========================================================================',
            f'  MISSION  : {self.status.upper():12s} | switches: {self.switches} | speed_set: {self.cruise_speed:.2f} m/s{done_str}',
            f'  ABS POS  : X = {abs_x:+6.2f} m | Y = {abs_y:+6.3f} m | Heading = {math.degrees(abs_th):+6.1f} deg | Dist = {abs_dist:5.2f} m',
            f'  COURSE   : x = {x:6.2f} m | y = {y:+6.3f} m | heading = {math.degrees(th):+6.1f} deg (IMU+Enc+Cam)',
            '------------------------------------------------------------------------',
            f'  CAMERA   : {cam_str}',
            f'  TOF 0x29 : {tof_str}',
            f'  IMU 0x68 : {imu_str}',
            f'  ENCODERS : {enc_str}',
            f'  CMD_VEL  : {cmd_str}',
            '------------------------------------------------------------------------',
            f'  CAMERA VIEW (Windows browser): http://{self.pi_ip}:8080/',
            '  CONTROLS : [a] ARM | [SPACE]/[s] STOP | [+]/[-] SPEED | [r] SET START | [q] QUIT',
            f'  ACTION   : {self.last_action}',
            '========================================================================',
        ]
        return '\033[H\033[J' + '\r\n'.join(lines) + '\r\n'


def main() -> None:
    rclpy.init()
    node = AMRDashboard()
    is_tty = sys.stdin.isatty()
    old_settings = termios.tcgetattr(sys.stdin) if is_tty else None
    try:
        if is_tty:
            tty.setcbreak(sys.stdin.fileno())
        last_draw = 0.0
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            node.sync_speed_from_controller()
            if is_tty and select.select([sys.stdin], [], [], 0.0)[0]:
                ch = sys.stdin.read(1)
                if ch in ('a', 'A'):
                    node.set_drive(True)
                elif ch in ('s', 'S', ' '):
                    node.set_drive(False)
                elif ch in ('+', '='):
                    node.adjust_speed(+0.10)
                elif ch in ('-', '_'):
                    node.adjust_speed(-0.10)
                elif ch in ('r', 'R'):
                    node.reset_yaw_angle()
                elif ch in ('q', 'Q'):
                    node.set_drive(False)
                    rclpy.spin_once(node, timeout_sec=0.1)
                    break
            now = time.monotonic()
            if now - last_draw >= 0.2:
                last_draw = now
                sys.stdout.write(node.render())
                sys.stdout.flush()
    except KeyboardInterrupt:
        node.set_drive(False)
        rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if old_settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
