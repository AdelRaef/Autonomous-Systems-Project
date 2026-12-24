#!/usr/bin/env python3
"""Real-robot ROS 2 Jazzy Mission Controller for Tasks 1 & 2.

Ports the validated simulation architecture from Simulation/ros_integration/
(mission_controller.py, adaptive_speed.py, lane_follower_imu.py, navigation_fusion.py)
to your physical Raspberry Pi 4 robot without modifying teammate_camera_bundle:

  Camera + Perception (teammate_camera_bundle, untouched):
    Subscribes: /lane_error       (std_msgs/Float32, normalized [-1, +1])
                /lane_detected    (std_msgs/Bool)
    Publishes:  /target_lane      (std_msgs/String, 'right' / 'left' for Task 2)

  Low-Level Hardware Bridge (Hardware/amr_hardware_bridge.py):
    Subscribes: /imu/data         (sensor_msgs/Imu, CCW +Z rad/s)
                /joint_states     (sensor_msgs/JointState, rad/s, 130 mm wheels)
                /tof/range        (sensor_msgs/Range, meters; +inf = clear)
    Publishes:  /cmd_vel          (geometry_msgs/Twist)

  Mission Telemetry (same topics as Simulation/ros_integration/mission_controller.py):
    Publishes:  /mission/status           (std_msgs/String)
                /mission/pose             (geometry_msgs/Pose2D)
                /mission/lane_switches    (std_msgs/Int32)
                /mission/completion_time  (std_msgs/Float32)
                /lane/fused_heading_error (std_msgs/Float32)
                /lane/target_speed        (std_msgs/Float32)
                /lane/measured_speed      (std_msgs/Float32)

Safety interlock:
  `enable_drive` defaults to False so you can verify calibration, pose, and steering
  on the floor before arming motion:
      ros2 param set /real_mission_controller enable_drive true
"""

import math
import time

import rclpy
from geometry_msgs.msg import Pose2D, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState, Range
from std_msgs.msg import Bool, Float32, Int32, String
from std_srvs.srv import Trigger
from statistics import mean, pstdev


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def smoothstep(s: float) -> float:
    """C2-continuous quintic smoothstep matching Simulation/ros_integration/mission_controller.py."""
    s = clamp(s, 0.0, 1.0)
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)


def ramp_reference(
    previous: float, target: float, dt: float, accel: float, decel: float, min_start: float = 0.18
) -> float:
    """Rate-limit forward speed changes; jump past motor stiction zone on start so both wheels break free together."""
    if target <= 0.0:
        return 0.0
    if previous <= 1e-4 and target > 0.0:
        return min(target, max(min_start, accel * dt))
    return clamp(target, max(0.0, previous - decel * dt), previous + accel * dt)


class StationaryGyroCalibration:
    """Matches Simulation/ros_integration/navigation_fusion.py GyroCalibration."""

    def __init__(self, duration_s: float = 0.6, min_samples: int = 20):
        self.duration_s = duration_s
        self.min_samples = min_samples
        self.samples: list[float] = []
        self.start: float | None = None
        self.bias: float | None = None

    def observe(self, stamp: float, rate: float, left_v: float, right_v: float) -> float | None:
        if self.bias is not None:
            return self.bias
        if (
            not all(math.isfinite(x) for x in (stamp, rate, left_v, right_v))
            or max(abs(left_v), abs(right_v)) > 0.025
            or abs(rate) > 0.15
        ):
            self.samples.clear()
            self.start = None
            return None
        if self.start is None:
            self.start = stamp
        self.samples.append(rate)
        if (stamp - self.start) >= self.duration_s and len(self.samples) >= self.min_samples:
            if pstdev(self.samples) <= 0.035:
                self.bias = mean(self.samples)
            else:
                self.samples.clear()
                self.start = None
        return self.bias


class RealMissionController(Node):
    """Autonomous Task 1 (10 m Lane Following) and Task 2 (10 m Obstacle Avoidance)."""

    def __init__(self):
        super().__init__('real_mission_controller')
        p = self.declare_parameter

        # --- Mission & Safety ---
        self.task = int(p('task', 1).value)
        if self.task not in (1, 2):
            raise ValueError('task must be 1 or 2')
        p('enable_drive', False)  # live-toggleable via `ros2 param set /real_mission_controller enable_drive true`
        self.control_rate_hz = float(p('control_rate_hz', 20.0).value)

        # --- Course Geometry (matches project PDF: 10 m length, 40 cm lanes) ---
        self.start_x = float(p('start_x', 0.0).value)
        self.goal_x = float(p('goal_x', 10.0).value)
        self.lane_width_m = float(p('lane_width_m', 0.40).value)
        self.tof_x_m = float(p('tof_x_m', 0.325).value)

        # --- Vehicle Geometry (physical robot with 130 mm wheels) ---
        self.wheel_radius_m = float(p('wheel_radius_m', 0.065).value)
        self.track_width_m = float(p('track_width_m', 0.20849).value)
        self.max_wheel_rpm = float(p('max_wheel_rpm', 250.0).value)

        # --- Speed Profile & Adaptive Scheduling (from adaptive_speed.py) ---
        self.finish_brake_before_goal = bool(p('finish_brake_before_goal', False).value)
        self.cruise_speed = float(p('cruise_speed', 0.55).value)
        self.correction_speed = float(p('correction_speed', 0.20).value)
        # Scales correction_speed proportionally with cruise_speed so high-speed runs never slam to 0.35 m/s
        self.correction_speed_ratio = float(p('correction_speed_ratio', 0.0).value)
        self.lane_change_speed = float(p('lane_change_speed', 0.25).value)
        self.recenter_speed = float(p('recenter_speed', 0.18).value)
        self.finish_speed = float(p('finish_speed', 0.22).value)
        self.obstacle_approach_speed = float(p('obstacle_approach_speed', 0.20).value)
        self.close_obstacle_speed = float(p('close_obstacle_speed', 0.08).value)
        self.acceleration = float(p('acceleration', 0.45).value)
        self.deceleration = float(p('deceleration', 0.70).value)
        self.finish_deceleration = float(p('finish_deceleration', 0.55).value)
        self.finish_slow_distance = float(p('finish_slow_distance', 0.60).value)
        self.finish_control_distance = float(p('finish_control_distance', 0.90).value)

        # --- Obstacle Detection & Task 2 Lane Switching (100% ToF-triggered at 60 cm) ---
        self.obstacle_slow_distance = float(p('obstacle_slow_distance', 0.95).value)
        self.switch_distance = float(p('switch_distance', 0.60).value)
        self.close_obstacle_distance = float(p('close_obstacle_distance', 0.30).value)
        self.emergency_stop_distance = float(p('emergency_stop_distance', 0.20).value)
        self.detect_confirm_count = int(p('detect_confirm_count', 2).value)
        self.clear_confirm_count = int(p('clear_confirm_count', 3).value)
        self.clear_range_m = float(p('clear_range_m', 0.95).value)
        self.lane_change_min_length = float(p('lane_change_min_length', 0.58).value)
        self.lane_change_max_length = float(p('lane_change_max_length', 0.90).value)
        self.lane_change_length_ratio = float(p('lane_change_length_ratio', 1.15).value)
        self.lane_change_lookahead = float(p('lane_change_lookahead', 0.25).value)
        self.lane_change_steering_gain = float(p('lane_change_steering_gain', 3.8).value)
        self.lane_change_yaw_limit = float(p('lane_change_yaw_limit', 2.00).value)
        # Immediate dodge heading angle (deg) during Task 2 lane change (clears obstacle fast without stopping!)
        self.lane_change_angle_deg = float(p('lane_change_angle_deg', 38.0).value)
        # Guaranteed sideways shift (m) per lane switch relative to current y (slightly > 0.40 m to compensate wheel slip)
        self.lane_switch_shift_m = float(p('lane_switch_shift_m', 0.46).value)

        # --- Cascaded Camera -> IMU Steering Gains (critically damped: no overshoot) ---
        # Camera error computes desired heading angle (rad); fast 50 Hz IMU tracks that angle.
        self.k_lat_angle = float(p('k_lat_angle', 0.35).value)          # rad of desired yaw per unit lane_error
        self.kd_lat_angle = float(p('kd_lat_angle', 0.18).value)        # strong damping to pre-straighten before center
        self.max_desired_angle = float(p('max_desired_angle', 0.30).value)  # max +/-17 deg turn-in toward center
        self.kp_heading = float(p('kp_heading', 2.00).value)            # critically damped 50 Hz IMU yaw tracker
        self.kd_yaw_rate = float(p('kd_yaw_rate', 0.32).value)          # strong IMU yaw-rate damping
        self.ki_heading_trim = float(p('ki_heading_trim', 0.04).value)
        self.max_cruise_yaw_rate = float(p('max_cruise_yaw_rate', 1.20).value)
        self.error_deadband = float(p('error_deadband', 0.035).value)
        self.d_filter_alpha = float(p('d_filter_alpha', 0.35).value)
        # Progressive border-guard gain: gentle near center (no zig-zag), stronger near lane borders
        self.border_guard_gain = float(p('border_guard_gain', 0.0).value)

        # --- Dual Lane-Loss Behavior (10 m Encoder+IMU Finish vs Off-Lane Spin Recovery) ---
        # Case 1: Near end of 10 m track (x >= finish_odometry_start_x) with |yaw| <= 10 deg ->
        #         switch to IMU+Encoder FINISH mode and brake accurately right at goal_x (10.0 m)!
        self.end_of_track_yaw_deg = float(p('end_of_track_yaw_deg', 10.0).value)
        self.end_of_track_lost_s = float(p('end_of_track_lost_s', 0.20).value)
        self.finish_odometry_start_x = float(p('finish_odometry_start_x', 8.0).value)
        # Case 2: Both lanes lost while drifted (|yaw| > 30 deg) -> fast opposite spin until lanes reacquired
        self.off_lane_spin_yaw_deg = float(p('off_lane_spin_yaw_deg', 30.0).value)
        self.recovery_spin_yaw_rate = float(p('recovery_spin_yaw_rate', 1.60).value)
        self.recovery_align_yaw_rate = float(p('recovery_align_yaw_rate', 1.15).value)
        self.recovery_confirm_frames = int(p('recovery_confirm_frames', 2).value)
        self.recovery_timeout_s = float(p('recovery_timeout_s', 6.0).value)

        # --- Adaptive Slowdown Thresholds ---
        self.lane_error_slow = float(p('lane_error_slow', 0.05).value)
        self.lane_error_full_slow = float(p('lane_error_full_slow', 0.30).value)
        self.heading_slow = float(p('heading_slow', 0.04).value)
        self.heading_full_slow = float(p('heading_full_slow', 0.22).value)
        self.turn_rate_slow = float(p('turn_rate_slow', 0.10).value)
        self.turn_rate_full_slow = float(p('turn_rate_full_slow', 0.55).value)

        # --- Sensor Timeouts & Robustness ---
        self.camera_timeout_s = float(p('camera_timeout_s', 0.60).value)
        self.imu_timeout_s = float(p('imu_timeout_s', 0.35).value)
        self.encoder_timeout_s = float(p('encoder_timeout_s', 0.35).value)
        self.tof_timeout_s = float(p('tof_timeout_s', 0.70).value)
        # Allow brief camera dropouts (e.g. glare/tape gap) using IMU heading hold before stopping
        self.camera_coast_s = float(p('camera_coast_s', 0.35).value)

        # --- Topics ---
        self.lane_error_topic = str(p('lane_error_topic', '/lane_error').value)
        self.lane_detected_topic = str(p('lane_detected_topic', '/lane_detected').value)
        self.target_lane_topic = str(p('target_lane_topic', '/target_lane').value)
        self.imu_topic = str(p('imu_topic', '/imu/data').value)
        self.joint_states_topic = str(p('joint_states_topic', '/joint_states').value)
        self.tof_topic = str(p('tof_topic', '/tof/range').value)
        self.cmd_vel_topic = str(p('cmd_vel_topic', '/cmd_vel').value)

        # --- State Variables ---
        self.gyro_cal = StationaryGyroCalibration()
        self.calibrated = False
        self.gyro_bias = 0.0
        self.theta = 0.0             # Robot yaw in world frame (rad, CCW positive)
        self.road_theta_ref = 0.0    # Gentle camera-trimmed straight road heading (rad)
        self.yaw_rate = math.nan     # Filtered/bias-corrected angular_velocity.z (rad/s)
        self.last_imu_stamp: float | None = None
        self.last_imu_rate = 0.0
        self.imu_time = -math.inf

        self.measured_left = math.nan
        self.measured_right = math.nan
        self.measured_speed = math.nan
        self.encoder_stamp: float | None = None
        self.last_pose_stamp: float | None = None
        self.last_pose_speed = 0.0
        self.encoder_time = -math.inf

        self.lane_error = math.nan
        self.lane_detected = False
        self.lane_error_time = -math.inf
        self.last_valid_camera_time = -math.inf
        self.lane_lost_since: float | None = None
        self.recovery_spin_dir = 0.0
        self.recovery_start_time = 0.0
        self.recovery_detected_frames = 0
        self.recenter_stable_ticks = 0
        self.prev_lane_error = 0.0
        self.d_lane_error = 0.0
        self.last_d_cam_time = -math.inf

        self.tof_range = math.nan
        self.tof_time = -math.inf
        self.detect_count = 0
        self.clear_count = 0

        # Course-relative pose & mission state
        self.x = self.start_x
        self.lane_center = 0.0 if self.task == 1 else -0.5 * self.lane_width_m
        self.y = self.lane_center
        self.mode = 'calibrating'
        self.switches = 0
        self.armed_for_obstacle = (self.task == 2)
        self.rearm_after_x = 0.0
        self.change_x = 0.0
        self.change_y = 0.0
        self.next_lane_y = self.lane_center
        self.change_length = 0.65
        self.change_start_time = 0.0
        self.recenter_x = 0.0
        self.recenter_start_time = 0.0
        self.recenter_stable_ticks = 0

        self.previous_reference = 0.0
        self.last_tick_time = time.monotonic()
        self.start_motion_time: float | None = None
        self.completion_time: float | None = None
        self.current_target_lane = 'right'
        self.last_lane_pub_time = -math.inf
        self.last_log_time = 0.0

        # --- ROS 2 Publishers ---
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.target_lane_pub = self.create_publisher(String, self.target_lane_topic, 10)
        self.status_pub = self.create_publisher(String, '/mission/status', 10)
        self.pose_pub = self.create_publisher(Pose2D, '/mission/pose', 10)
        self.switch_pub = self.create_publisher(Int32, '/mission/lane_switches', 10)
        self.time_pub = self.create_publisher(Float32, '/mission/completion_time', 10)
        self.heading_pub = self.create_publisher(Float32, '/lane/fused_heading_error', 10)
        self.target_speed_pub = self.create_publisher(Float32, '/lane/target_speed', 10)
        self.measured_speed_pub = self.create_publisher(Float32, '/lane/measured_speed', 10)

        # --- ROS 2 Subscribers ---
        self.create_subscription(Float32, self.lane_error_topic, self._on_lane_error, 10)
        self.create_subscription(Bool, self.lane_detected_topic, self._on_lane_detected, 10)
        self.create_subscription(Imu, self.imu_topic, self._on_imu, qos_profile_sensor_data)
        self.create_subscription(JointState, self.joint_states_topic, self._on_joint_states, qos_profile_sensor_data)
        self.create_subscription(Range, self.tof_topic, self._on_tof, qos_profile_sensor_data)

        # --- ROS 2 Services ---
        # Called by amr_dashboard.py when pressing [r] so turning the car 180 deg resets pose & yaw cleanly
        self.create_service(Trigger, '/real_mission_controller/reset_run', self._on_reset_run)

        # Tell teammate's lane_detector_node the initial target lane for Task 2
        if self.task == 2:
            self._publish_target_lane('right')

        self.create_timer(1.0 / max(1.0, self.control_rate_hz), self._tick)
        self.get_logger().info(
            f'RealMissionController started | Task {self.task} | cruise={self.cruise_speed:.2f} m/s | '
            f'goal={self.goal_x:.2f} m | R={self.wheel_radius_m:.3f} m | '
            f'enable_drive={self._is_drive_enabled()} (arm via: ros2 param set /real_mission_controller enable_drive true)'
        )

    def _is_drive_enabled(self) -> bool:
        return bool(self.get_parameter('enable_drive').value)

    def _reset_run_pose(self) -> None:
        """Reset course pose (x=0, y=lane_center, theta=0) so starting in any heading works cleanly."""
        self.x = self.start_x
        self.lane_center = 0.0 if self.task == 1 else -0.5 * self.lane_width_m
        self.y = self.lane_center
        self.theta = 0.0
        self.road_theta_ref = 0.0
        self.switches = 0
        self.armed_for_obstacle = (self.task == 2)
        self.rearm_after_x = 0.0
        self.detect_count = 0
        self.clear_count = 0
        self.lane_lost_since = None
        self.recovery_detected_frames = 0
        self.recenter_stable_ticks = 0
        self.prev_lane_error = 0.0
        self.d_lane_error = 0.0
        self.last_d_cam_time = -math.inf
        self.previous_reference = 0.0
        self.start_motion_time = None
        self.completion_time = None
        self.current_target_lane = 'right'
        if self.task == 2:
            self._publish_target_lane('right')
        if self.calibrated:
            self.mode = 'cruise'

    def _on_reset_run(self, _request, response):
        self._reset_run_pose()
        self.get_logger().info('Run pose & IMU heading reset to (x=0.00 m, theta=0.0 deg) — ready to drive!')
        response.success = True
        response.message = 'Pose and heading reset to 0'
        return response

    def _publish_target_lane(self, lane_name: str) -> None:
        self.target_lane_pub.publish(String(data=lane_name))

    def _change_mode(self, new_mode: str) -> None:
        if self.mode == new_mode:
            return
        self.mode = new_mode
        self.get_logger().info(
            f'Mode -> {new_mode.upper()} | x={self.x:.2f} m, y={self.y:+.3f} m, '
            f'theta={math.degrees(self.theta):+.1f} deg, switches={self.switches}'
        )
        if new_mode in ('finished', 'blocked', 'incomplete') and self.start_motion_time is not None:
            elapsed = max(0.0, time.monotonic() - self.start_motion_time)
            if new_mode == 'finished':
                self.completion_time = elapsed
                self.time_pub.publish(Float32(data=float(elapsed)))
                self.get_logger().info(f'TASK {self.task} COMPLETE | Completion time: {elapsed:.2f} s')
            else:
                self.get_logger().warn(f'TASK {self.task} {new_mode.upper()} | Elapsed: {elapsed:.2f} s')

    # =========================================================================
    # SENSOR CALLBACKS (Localization + Perception + Obstacle Trigger)
    # =========================================================================
    def _on_lane_error(self, msg: Float32) -> None:
        now = time.monotonic()
        val = float(msg.data)
        self.lane_error = val if math.isfinite(val) else math.nan
        self.lane_error_time = now
        if math.isfinite(self.lane_error) and self.lane_detected:
            self.last_valid_camera_time = now
            # Compute derivative ONLY on real new camera frames using true inter-frame dt!
            # (Eliminates 3-5x sawtooth spikes when 50 Hz _tick divided by 0.02 s on 15 Hz camera frames!)
            err = clamp(self.lane_error, -1.0, 1.0)
            eff_err = 0.0 if abs(err) < self.error_deadband else err
            cam_dt = now - self.last_d_cam_time
            if 0.02 <= cam_dt <= 0.30:
                raw_d = clamp((eff_err - self.prev_lane_error) / cam_dt, -3.0, 3.0)
                self.d_lane_error = self.d_filter_alpha * raw_d + (1.0 - self.d_filter_alpha) * self.d_lane_error
            else:
                self.d_lane_error = 0.0
            self.prev_lane_error = eff_err
            self.last_d_cam_time = now

    def _on_lane_detected(self, msg: Bool) -> None:
        self.lane_detected = bool(msg.data)
        if self.lane_detected and math.isfinite(self.lane_error):
            self.last_valid_camera_time = time.monotonic()

    def _on_imu(self, msg: Imu) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        raw_gz = float(msg.angular_velocity.z)
        self.imu_time = time.monotonic()

        if not self.calibrated:
            bias = self.gyro_cal.observe(stamp, raw_gz, self.measured_left, self.measured_right)
            if bias is not None:
                self.gyro_bias = bias
                self.calibrated = True
                self.theta = 0.0
                self.last_imu_stamp = stamp
                self.last_imu_rate = 0.0
                self.yaw_rate = 0.0
                self.get_logger().info(f'Stationary gyro calibration complete: bias={bias:+.5f} rad/s')
                self._change_mode('cruise')
            return

        if not math.isfinite(raw_gz):
            self.yaw_rate = math.nan
            return

        rate = raw_gz - self.gyro_bias
        if self.last_imu_stamp is not None:
            dt = stamp - self.last_imu_stamp
            if 0.0 < dt <= 0.3:
                # Trapezoidal integration of CCW yaw angle
                self.theta = wrap(self.theta + 0.5 * (self.last_imu_rate + rate) * dt)
        self.last_imu_stamp = stamp
        self.last_imu_rate = rate
        self.yaw_rate = rate

    def _on_joint_states(self, msg: JointState) -> None:
        velocities = dict(zip(msg.name, msg.velocity))
        left_rad_s = velocities.get('left_wheel_joint', math.nan)
        right_rad_s = velocities.get('right_wheel_joint', math.nan)
        self.measured_left = self.wheel_radius_m * left_rad_s
        self.measured_right = self.wheel_radius_m * right_rad_s
        self.measured_speed = 0.5 * (self.measured_left + self.measured_right)
        self.encoder_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.encoder_time = time.monotonic()

        if self.calibrated and self.last_pose_stamp is not None:
            dt = self.encoder_stamp - self.last_pose_stamp
            if 0.0 < dt < 0.3 and math.isfinite(self.measured_speed):
                speed = 0.5 * (self.measured_speed + self.last_pose_speed)
                self.x += speed * math.cos(self.theta) * dt
                self.y += speed * math.sin(self.theta) * dt
        self.last_pose_stamp = self.encoder_stamp
        self.last_pose_speed = self.measured_speed if math.isfinite(self.measured_speed) else 0.0

    def _on_tof(self, msg: Range) -> None:
        self.tof_range = float(msg.range)
        self.tof_time = time.monotonic()
        # Trigger obstacle detection for ANY valid reading strictly less than switch_distance (< 0.90 m)
        if math.isfinite(self.tof_range) and self.emergency_stop_distance < self.tof_range < self.switch_distance:
            self.detect_count += 1
        else:
            self.detect_count = 0

        if self.tof_range > self.clear_range_m:  # Note: +inf > clear_range_m is True
            self.clear_count += 1
        else:
            self.clear_count = 0

    # =========================================================================
    # TASK 2 STATE TRANSITIONS (consistent full-shift S-curve + smooth handoff)
    # =========================================================================
    def _begin_lane_switch(self) -> None:
        self.change_x = self.x
        self.change_y = self.y
        # Always shift a full, consistent sideways distance from the robot's ACTUAL current y
        # (immune to any prior lateral odometry drift before the obstacle!)
        if self.current_target_lane == 'right':
            next_lane_name = 'left'
            switch_dir = 1.0
        else:
            next_lane_name = 'right'
            switch_dir = -1.0
        self.lane_switch_shift_m = max(0.25, float(self.get_parameter('lane_switch_shift_m').value))
        self.lane_change_angle_deg = clamp(float(self.get_parameter('lane_change_angle_deg').value), 18.0, 55.0)
        self.lane_change_length_ratio = max(0.60, float(self.get_parameter('lane_change_length_ratio').value))
        # Compensate for robot's exact lateral position inside current lane when ToF triggers
        # so EVERY run lands at the exact center of the adjacent lane (not +/- 5 cm off!)
        err_m = (
            clamp(self.lane_error, -0.5, 0.5) * (0.5 * self.lane_width_m)
            if (self.lane_detected and math.isfinite(self.lane_error))
            else 0.0
        )
        effective_shift = clamp(self.lane_switch_shift_m - switch_dir * err_m, 0.32, 0.52)
        self.next_lane_y = self.change_y + switch_dir * effective_shift
        # Scale S-curve forward length directly with detected ToF obstacle distance
        self.change_length = clamp(
            self.tof_range * self.lane_change_length_ratio,
            self.lane_change_min_length,
            self.lane_change_max_length,
        )
        self.change_start_time = time.monotonic()
        # Prevent re-triggering on the same obstacle while passing alongside it
        self.rearm_after_x = self.x + self.tof_x_m + self.tof_range + 0.25
        self.armed_for_obstacle = False

        self.current_target_lane = next_lane_name
        self._publish_target_lane(next_lane_name)
        self.get_logger().info(
            f'Obstacle detected at {self.tof_range:.2f} m -> switching to {next_lane_name.upper()} lane '
            f'(shift={switch_dir * self.lane_switch_shift_m:+.2f} m, dodge_angle={self.lane_change_angle_deg:.0f} deg)'
        )
        self._change_mode('lane_change')

    def _begin_recenter(self) -> None:
        self.recenter_x = self.x
        self.recenter_start_time = time.monotonic()
        self.recenter_stable_ticks = 0
        self.lane_center = self.next_lane_y
        # Seed prev_lane_error with current camera error to prevent derivative kick
        self.prev_lane_error = (
            clamp(self.lane_error, -1.0, 1.0)
            if (self.lane_detected and math.isfinite(self.lane_error))
            else 0.0
        )
        self.d_lane_error = 0.0
        self.last_d_cam_time = -math.inf
        self._change_mode('recenter')

    def _complete_switch(self) -> None:
        self.lane_center = self.next_lane_y
        if self.lane_detected and math.isfinite(self.lane_error) and abs(self.lane_error) <= 0.65:
            # Re-anchor lateral odometry to the camera's measured position in the new lane
            self.y = self.lane_center + self.lane_error * (0.5 * self.lane_width_m)
            # CRITICAL: seed prev_lane_error to current error (NOT 0.0!) so tick 1 of CRUISE has ZERO derivative kick/fishtail!
            self.prev_lane_error = clamp(self.lane_error, -1.0, 1.0)
        else:
            self.y = self.lane_center
            self.prev_lane_error = 0.0
        self.switches += 1
        self.detect_count = 0
        self.clear_count = 0
        self.d_lane_error = 0.0
        self.last_d_cam_time = -math.inf
        self.lane_lost_since = None
        self._change_mode('cruise')

    # =========================================================================
    # ADAPTIVE SPEED & CONTROL COMPUTATION
    # =========================================================================
    def _compute_speed_cap(self, mode: str, err_abs: float, heading_abs: float, yaw_cmd_abs: float) -> float:
        remaining = self.goal_x - self.x
        estop_limit = min(0.10, self.emergency_stop_distance) if mode == 'lane_change' else self.emergency_stop_distance
        if math.isnan(self.tof_range) or self.tof_range <= estop_limit or remaining <= 0.01:
            return 0.0

        if mode == 'cruise':
            severity = max(
                (err_abs - self.lane_error_slow) / max(1e-3, self.lane_error_full_slow - self.lane_error_slow),
                (heading_abs - self.heading_slow) / max(1e-3, self.heading_full_slow - self.heading_slow),
                (yaw_cmd_abs - self.turn_rate_slow) / max(1e-3, self.turn_rate_full_slow - self.turn_rate_slow),
            )
            eff_corr_speed = max(self.correction_speed, self.correction_speed_ratio * self.cruise_speed)
            speed = self.cruise_speed - (
                self.cruise_speed - min(self.cruise_speed, eff_corr_speed)
            ) * clamp(severity, 0.0, 1.0)
        elif mode == 'lane_change':
            # Smooth continuous highway-style lane change (never stops to turn!)
            speed = min(self.cruise_speed, self.lane_change_speed) * clamp(
                1.0 - max(0.0, heading_abs - 0.40) / 1.20, 0.80, 1.0
            )
        elif mode == 'finish':
            if self.finish_brake_before_goal:
                finish_cap = min(self.cruise_speed, self.finish_speed) if remaining <= self.finish_slow_distance else self.cruise_speed
                speed = finish_cap * clamp(1.0 - heading_abs / 0.45, 0.25, 1.0)
            else:
                # Zero pre-finish deceleration: hold full cruise_speed past 10 m, then stop at goal_x!
                speed = self.cruise_speed
        else:
            return 0.0

        # Progressive slowdown only if an obstacle is VERY close during CRUISE (Task 2 only).
        # Normal early detection at switch_distance (e.g. 0.95 m) switches smoothly WITHOUT braking first!
        if self.task == 2 and mode == 'cruise' and math.isfinite(self.tof_range):
            if self.tof_range < self.close_obstacle_distance:
                speed = min(speed, self.close_obstacle_speed)
            elif self.obstacle_slow_distance > self.switch_distance + 0.05 and self.tof_range <= self.obstacle_slow_distance:
                low = self.switch_distance
                frac = clamp((self.tof_range - low) / max(0.05, self.obstacle_slow_distance - low), 0.0, 1.0)
                approach = min(self.cruise_speed, self.obstacle_approach_speed)
                obstacle_cap = approach + (self.cruise_speed - approach) * frac
                speed = min(speed, obstacle_cap)

        # Optional pre-finish braking (disabled when finish_brake_before_goal is False)
        if self.finish_brake_before_goal:
            f_decel = min(self.deceleration, self.finish_deceleration)
            speed = min(speed, math.sqrt(2.0 * f_decel * max(0.0, remaining)))
            if remaining <= self.finish_slow_distance:
                speed = min(speed, self.finish_speed)
            else:
                speed = min(
                    speed,
                    math.sqrt(self.finish_speed * self.finish_speed + 2.0 * f_decel * (remaining - self.finish_slow_distance)),
                )
        return max(0.0, speed)

    def _apply_wheel_budget(self, linear_x: float, angular_z: float) -> tuple[float, float]:
        if self.max_wheel_rpm <= 0.0:
            return linear_x, angular_z
        max_wheel_v = self.max_wheel_rpm * (2.0 * math.pi * self.wheel_radius_m / 60.0)
        v_left = linear_x - 0.5 * self.track_width_m * angular_z
        v_right = linear_x + 0.5 * self.track_width_m * angular_z
        peak = max(abs(v_left), abs(v_right))
        if peak > max_wheel_v and peak > 1e-9:
            scale = max_wheel_v / peak
            return linear_x * scale, angular_z * scale
        return linear_x, angular_z

    def _fuse_camera_lateral_y(self) -> None:
        """Gently fuse lateral odometry y with normalized camera error in the active lane."""
        if not self.lane_detected or not math.isfinite(self.lane_error) or abs(self.lane_error) > 0.65:
            return
        # lane_error > 0 => lane center appears right => robot is left (+y) of lane_center
        observed_y = self.lane_center + self.lane_error * (0.5 * self.lane_width_m)
        if abs(observed_y - self.lane_center) <= 0.18:
            self.y += 0.15 * (observed_y - self.y)

    def _publish_telemetry(self, target_speed: float) -> None:
        self.status_pub.publish(String(data=self.mode))
        self.pose_pub.publish(Pose2D(x=float(self.x), y=float(self.y), theta=float(self.theta)))
        self.switch_pub.publish(Int32(data=int(self.switches)))
        self.heading_pub.publish(Float32(data=float(-self.theta)))
        self.target_speed_pub.publish(Float32(data=float(target_speed)))
        self.measured_speed_pub.publish(
            Float32(data=float(self.measured_speed) if math.isfinite(self.measured_speed) else math.nan)
        )

    # =========================================================================
    # MAIN CONTROL LOOP (20 Hz)
    # =========================================================================
    def _tick(self) -> None:
        now = time.monotonic()
        dt = clamp(now - self.last_tick_time, 1e-3, 0.3)
        self.last_tick_time = now

        # Periodically remind lane_detector_node of the active lane in Task 2 (harmless no-op if unchanged)
        if self.task == 2 and (now - self.last_lane_pub_time) >= 0.5:
            self._publish_target_lane(self.current_target_lane)
            self.last_lane_pub_time = now

        drive_enabled = self._is_drive_enabled()
        # Allow manual live speed, goal & ToF trigger changes via dashboard or `ros2 param set`
        self.cruise_speed = max(0.10, float(self.get_parameter('cruise_speed').value))
        self.correction_speed = max(0.10, float(self.get_parameter('correction_speed').value))
        self.goal_x = max(1.0, float(self.get_parameter('goal_x').value))
        self.switch_distance = max(self.emergency_stop_distance + 0.05, float(self.get_parameter('switch_distance').value))
        cmd_v, cmd_w = 0.0, 0.0
        target_cap = 0.0

        # 1. Stationary gyro calibration at startup
        if not self.calibrated:
            self._emit_command(0.0, 0.0, 0.0, now, 'CALIBRATING')
            return

        # 2. Terminal mission states (disarming recovers from 'blocked'; press [r] to start a new run after 'finished')
        if self.mode == 'blocked' and not drive_enabled:
            self.mode = 'cruise'
            self.detect_count = 0
            self.clear_count = 0
            self.get_logger().info('Disarmed -> cleared BLOCKED state; ready to re-arm.')

        if self.mode in ('finished', 'blocked', 'incomplete'):
            self.previous_reference = 0.0
            self._emit_command(0.0, 0.0, 0.0, now, self.mode.upper())
            return

        # 3. Hold at zero while disarmed; BEFORE motion starts, keep (x=0, y=lane_center, theta=0)
        #    so rotating the car 180 deg to start from the opposite direction NEVER causes spinning!
        if not drive_enabled:
            self.previous_reference = 0.0
            if self.start_motion_time is None:
                self.x = self.start_x
                self.y = self.lane_center
                self.theta = 0.0
                self.road_theta_ref = 0.0
            # Seed prev_lane_error while disarmed so arming NEVER creates a Tick-1 derivative steering kick!
            if self.lane_detected and math.isfinite(self.lane_error):
                err_now = clamp(self.lane_error, -1.0, 1.0)
                self.prev_lane_error = 0.0 if abs(err_now) < self.error_deadband else err_now
            else:
                self.prev_lane_error = 0.0
            self.d_lane_error = 0.0
            self.last_d_cam_time = -math.inf
            self._emit_command(0.0, 0.0, 0.0, now, 'DISARMED')
            return

        # 4. Essential sensor freshness checks (IMU, Encoders, ToF)
        imu_ok = math.isfinite(self.yaw_rate) and (now - self.imu_time) < self.imu_timeout_s
        enc_ok = math.isfinite(self.measured_speed) and (now - self.encoder_time) < self.encoder_timeout_s
        tof_ok = (not math.isnan(self.tof_range)) and (now - self.tof_time) < self.tof_timeout_s
        if not (imu_ok and enc_ok and tof_ok):
            self.previous_reference = 0.0
            missing = ','.join(
                name for name, ok in (('IMU', imu_ok), ('ENC', enc_ok), ('TOF', tof_ok)) if not ok
            )
            self._emit_command(0.0, 0.0, 0.0, now, f'WAIT({missing})')
            return

        # 5. Emergency ToF obstacle stop (only while armed/driving)
        active_estop = min(0.10, self.emergency_stop_distance) if self.mode == 'lane_change' else self.emergency_stop_distance
        if self.tof_range <= active_estop:
            self.previous_reference = 0.0
            self._change_mode('blocked')
            self._emit_command(0.0, 0.0, 0.0, now, f'ESTOP({self.tof_range:.2f}m)')
            return

        # 6. Finish line check (10 m track measured dynamically by wheel encoders + IMU)
        if self.x >= self.goal_x - 0.01:
            self.previous_reference = 0.0
            self._change_mode('finished')
            self._emit_command(0.0, 0.0, 0.0, now, self.mode.upper())
            return

        if self.start_motion_time is None:
            self.start_motion_time = now
            self.get_logger().info(f'Motion armed — starting Task {self.task} run!')

        camera_fresh = (
            self.lane_detected
            and math.isfinite(self.lane_error)
            and (now - self.lane_error_time) < self.camera_timeout_s
        )
        camera_coasting = (not camera_fresh) and (now - self.last_valid_camera_time) < self.camera_coast_s

        # ---------------------------------------------------------------------
        # STATE: CRUISE (Camera lateral + IMU heading stabilization)
        # ---------------------------------------------------------------------
        if self.mode == 'cruise':
            if camera_fresh:
                self._fuse_camera_lateral_y()

            if self.x >= self.goal_x - self.finish_control_distance:
                self._change_mode('finish')
            elif self.task == 2:
                # 100% sensor-driven: reacts to ANY obstacle detected by ToF (no hardcoded positions or count)
                if (
                    not self.armed_for_obstacle
                    and self.clear_count >= self.clear_confirm_count
                    and self.x >= self.rearm_after_x
                ):
                    self.armed_for_obstacle = True
                    self.get_logger().info(f'Obstacle detector re-armed at x={self.x:.2f} m')
                if self.armed_for_obstacle and self.detect_count >= self.detect_confirm_count:
                    self._begin_lane_switch()

        # ---------------------------------------------------------------------
        # STATE: LANE_CHANGE (Immediate Turn-Out + Smooth Straightening into New Lane)
        # ---------------------------------------------------------------------
        if self.mode == 'lane_change':
            dx_change = self.x - self.change_x
            switch_dir = 1.0 if self.next_lane_y >= self.change_y else -1.0
            lat_total = max(0.15, abs(self.next_lane_y - self.change_y))
            lat_done = (self.y - self.change_y) * switch_dir
            lat_frac = clamp(lat_done / lat_total, 0.0, 1.3)
            rel_theta = wrap(self.theta - self.road_theta_ref)
            rel_theta_abs = abs(rel_theta)

            # Exit LANE_CHANGE once the robot has moved cleanly into the adjacent lane AND started straightening!
            # Always pass through low-speed RECENTER so heading fully stabilizes before accelerating back to 0.85 m/s.
            ready_to_recenter = (
                lat_frac >= 0.92
                and rel_theta_abs <= 0.14
            )
            overrun_handoff = (
                (now - self.change_start_time) > 7.5
                or dx_change >= 1.35
            )

            if ready_to_recenter:
                self._begin_recenter()
            elif overrun_handoff:
                self.get_logger().info(
                    f'Lane-change handoff (dx={dx_change:.2f} m, lat={lat_done:.2f}/{lat_total:.2f} m) -> RECENTER'
                )
                self._begin_recenter()
            else:
                # Phase 1 (0..60% sideways): low-speed immediate dodge angle to clear obstacle cleanly
                # Phase 2 (60..100% sideways): smooth linear taper back to 0 deg (road_theta_ref)
                dodge_rad = math.radians(self.lane_change_angle_deg)
                if lat_frac < 0.60:
                    desired_theta = self.road_theta_ref + switch_dir * dodge_rad
                else:
                    taper = clamp((1.0 - lat_frac) / 0.40, 0.0, 1.0)
                    desired_theta = self.road_theta_ref + switch_dir * dodge_rad * taper

                theta_err = wrap(desired_theta - self.theta)
                lc_gain = self.lane_change_steering_gain if lat_frac < 0.60 else max(2.4, 0.72 * self.lane_change_steering_gain)
                lc_kd = 0.22 if lat_frac < 0.60 else max(self.kd_yaw_rate, 0.36)
                # Gentle yaw cap during first 0.12 s while braking from 0.85 -> 0.26 m/s (prevents inconsistent wheel slip!)
                yaw_lim = 0.95 if (now - self.change_start_time) < 0.12 else self.lane_change_yaw_limit
                cmd_w = clamp(
                    lc_gain * theta_err - lc_kd * self.yaw_rate,
                    -yaw_lim,
                    yaw_lim,
                )
                target_cap = self._compute_speed_cap('lane_change', 0.0, abs(theta_err), abs(cmd_w))
                # If obstacle corner is still close (< 0.24 m) during initial turn-out, ease forward speed so
                # the robot turns sharply clear of the corner instead of hitting it or tripping ESTOP!
                if math.isfinite(self.tof_range) and self.tof_range < 0.24 and lat_frac < 0.50:
                    target_cap = min(target_cap, 0.14)
                cmd_v = ramp_reference(self.previous_reference, target_cap, dt, self.acceleration, self.deceleration)
                self.previous_reference = cmd_v
                cmd_v, cmd_w = self._apply_wheel_budget(cmd_v, cmd_w)
                self._emit_command(cmd_v, cmd_w, target_cap, now, 'LANE_CHANGE')
                return

        # ---------------------------------------------------------------------
        # STATE: RECENTER (Low-speed heading & lane stabilization before resuming cruise!)
        # ---------------------------------------------------------------------
        if self.mode == 'recenter':
            if camera_fresh:
                self._fuse_camera_lateral_y()

            rel_theta = abs(wrap(self.theta - self.road_theta_ref))
            recenter_dx = self.x - self.recenter_x
            recenter_dt = now - self.recenter_start_time

            # Confirm heading is dead-straight (< 4.5 deg), yaw rate settled, and centered in new lane
            # for 5 consecutive ticks (0.10 s) before accelerating back to full cruise speed!
            if camera_fresh and abs(self.lane_error) < 0.22 and rel_theta < 0.08 and abs(self.yaw_rate) < 0.18:
                self.recenter_stable_ticks += 1
            else:
                self.recenter_stable_ticks = 0

            if (
                self.recenter_stable_ticks >= 5
                or ((recenter_dx >= 0.80 or recenter_dt >= 4.0) and rel_theta < 0.16)
            ):
                self._complete_switch()
            elif recenter_dt > 6.5 or recenter_dx > 1.30:
                self.get_logger().warn('Recenter fallback -> handing off to CRUISE')
                self._complete_switch()
            else:
                if camera_fresh:
                    # Critically-damped Camera PD at low speed using true camera-rate derivative!
                    err = clamp(self.lane_error, -1.0, 1.0)
                    eff_err = 0.0 if abs(err) < self.error_deadband else err
                    desired_theta = self.road_theta_ref + clamp(
                        -(self.k_lat_angle * eff_err + self.kd_lat_angle * self.d_lane_error),
                        -0.24,
                        0.24,
                    )
                else:
                    # Straighten cleanly onto road_theta_ref until camera locks onto the new lane lines
                    desired_theta = self.road_theta_ref + clamp(math.atan2(self.lane_center - self.y, 0.45), -0.18, 0.18)
                theta_err = wrap(desired_theta - self.theta)
                cmd_w = clamp(
                    self.kp_heading * theta_err - max(self.kd_yaw_rate, 0.34) * self.yaw_rate,
                    -0.95,
                    0.95,
                )
                target_cap = min(self.cruise_speed, self.recenter_speed)
                if not camera_fresh:
                    target_cap = min(target_cap, 0.18)
                cmd_v = ramp_reference(self.previous_reference, target_cap, dt, self.acceleration, self.deceleration)
                self.previous_reference = cmd_v
                cmd_v, cmd_w = self._apply_wheel_budget(cmd_v, cmd_w)
                self._emit_command(cmd_v, cmd_w, target_cap, now, 'RECENTER')
                return

        # ---------------------------------------------------------------------
        # STATE: RECOVER_SPIN (Case 2: Off-lane drift > 30 deg -> spin opposite until lane found)
        # ---------------------------------------------------------------------
        if self.mode == 'recover_spin':
            if (now - self.recovery_start_time) > self.recovery_timeout_s:
                self.get_logger().warn('Off-lane spin recovery timed out — stopping safely')
                self.previous_reference = 0.0
                self._change_mode('blocked')
                self._emit_command(0.0, 0.0, 0.0, now, 'RECOVER_TIMEOUT')
                return

            # Confirm lane is stably reacquired AND robot is turned back within +/-20 deg (both lanes back in view)
            if camera_fresh and abs(math.degrees(self.theta)) <= 20.0:
                self.recovery_detected_frames += 1
            else:
                self.recovery_detected_frames = 0

            if self.recovery_detected_frames >= self.recovery_confirm_frames:
                self.get_logger().info(
                    f'Lane reacquired after spin recovery (theta={math.degrees(self.theta):+.1f} deg, '
                    f'err={self.lane_error:+.3f}) -> resuming CRUISE'
                )
                self.prev_lane_error = 0.0
                self.d_lane_error = 0.0
                self.lane_lost_since = None
                self.recovery_detected_frames = 0
                self._change_mode('cruise')
            else:
                # Spin in place opposite to the drifted yaw direction until camera detects the lane again
                yaw_deg = math.degrees(self.theta)
                if abs(yaw_deg) > 10.0:
                    self.recovery_spin_dir = -1.0 if yaw_deg > 0.0 else 1.0
                spin_rate = self.recovery_spin_yaw_rate if abs(yaw_deg) > self.off_lane_spin_yaw_deg else self.recovery_align_yaw_rate
                cmd_w = self.recovery_spin_dir * spin_rate
                self.previous_reference = 0.0
                self._emit_command(0.0, cmd_w, 0.0, now, f'RECOVER_SPIN({yaw_deg:+.0f}deg)')
                return

        # ---------------------------------------------------------------------
        # STATE: FINISH (Exact 10 m final approach using IMU + Encoder Odometry)
        # ---------------------------------------------------------------------
        if self.mode == 'finish':
            # Near the 10 m finish line, black tape disappears ahead of the camera before the robot
            # crosses 10.0 m. Hold straight with IMU + Encoder odometry and brake smoothly to goal_x!
            if camera_fresh:
                self.lane_lost_since = None
                self._fuse_camera_lateral_y()
                desired_theta = clamp(
                    self.road_theta_ref - 0.35 * self.lane_error + 1.2 * (self.lane_center - self.y),
                    -0.25,
                    0.25,
                )
            else:
                desired_theta = clamp(
                    self.road_theta_ref + 1.5 * (self.lane_center - self.y),
                    -0.25,
                    0.25,
                )

            theta_err = wrap(desired_theta - self.theta)
            cmd_w = clamp(
                self.kp_heading * theta_err - self.kd_yaw_rate * self.yaw_rate,
                -0.65,
                0.65,
            )
            target_cap = self._compute_speed_cap('finish', 0.0, abs(theta_err), abs(cmd_w))
            decel = min(self.deceleration, self.finish_deceleration)
            cmd_v = ramp_reference(self.previous_reference, target_cap, dt, self.acceleration, decel)
            self.previous_reference = cmd_v
            cmd_v, cmd_w = self._apply_wheel_budget(cmd_v, cmd_w)
            self._emit_command(cmd_v, cmd_w, target_cap, now, 'FINISH(IMU+ENC)')
            return

        # ---------------------------------------------------------------------
        # STATE: CRUISE EXECUTION (Cascaded Camera -> IMU Control + Dual Lane-Loss)
        # ---------------------------------------------------------------------
        if not camera_fresh:
            if self.lane_lost_since is None:
                self.lane_lost_since = now
            lost_duration = now - self.lane_lost_since
            yaw_deg = math.degrees(wrap(self.theta - self.road_theta_ref))

            # Case 2 (immediate): Drifted off lane with |yaw| > 30 deg -> spin in opposite direction!
            if abs(yaw_deg) > self.off_lane_spin_yaw_deg:
                self.recovery_spin_dir = -1.0 if yaw_deg > 0.0 else 1.0
                self.recovery_start_time = now
                self.recovery_detected_frames = 0
                self.previous_reference = 0.0
                self.get_logger().warn(
                    f'Off-lane drift detected (no lane & yaw={yaw_deg:+.1f} deg > +/-{self.off_lane_spin_yaw_deg:.0f} deg) '
                    f'-> spinning {"CW (-)" if self.recovery_spin_dir < 0 else "CCW (+)"} to reacquire lane'
                )
                self._change_mode('recover_spin')
                self._emit_command(0.0, self.recovery_spin_dir * self.recovery_spin_yaw_rate, 0.0, now, 'RECOVER_SPIN')
                return

            # Case 1: Approaching 10 m end of track (no lane while straight within -10..+10 deg) ->
            #         switch to IMU + Encoder odometry FINISH mode so the car stops accurately at 10.0 m!
            if lost_duration >= self.end_of_track_lost_s and abs(yaw_deg) <= self.end_of_track_yaw_deg:
                if self.x >= self.finish_odometry_start_x:
                    self.get_logger().info(
                        f'Tape ended ahead at x={self.x:.2f} m (yaw={yaw_deg:+.1f} deg) -> '
                        f'finishing remaining {max(0.0, self.goal_x - self.x):.2f} m on IMU + Encoders!'
                    )
                    self._change_mode('finish')
                    return
                # Mid-track straight lane loss (brief glare/gap): coast straight on IMU up to 0.6 s, else stop safely
                if lost_duration >= 0.60:
                    self.previous_reference = 0.0
                    self._emit_command(0.0, 0.0, 0.0, now, 'LANE_LOST')
                    return

            # Intermediate angle (10..30 deg): only spin-recover if lane stays lost for >= 0.65 s
            # (brief 0.2 s camera flickers keep rolling smoothly on IMU instead of slamming to v = 0!)
            if lost_duration >= 0.65 and abs(yaw_deg) > self.end_of_track_yaw_deg:
                self.recovery_spin_dir = -1.0 if yaw_deg > 0.0 else 1.0
                self.recovery_start_time = now
                self.recovery_detected_frames = 0
                self.previous_reference = 0.0
                self.get_logger().warn(
                    f'Lane lost at yaw={yaw_deg:+.1f} deg -> spinning back toward lane center'
                )
                self._change_mode('recover_spin')
                self._emit_command(0.0, self.recovery_spin_dir * self.recovery_align_yaw_rate, 0.0, now, 'RECOVER_SPIN')
                return

            # Brief camera flicker: hold straight heading tightly with IMU without slamming on brakes
            heading_err = wrap(self.road_theta_ref - self.theta)
            cmd_w = clamp(self.kp_heading * heading_err - self.kd_yaw_rate * self.yaw_rate, -self.max_cruise_yaw_rate, self.max_cruise_yaw_rate)
            eff_corr_speed = max(self.correction_speed, self.correction_speed_ratio * self.cruise_speed)
            target_cap = min(self._compute_speed_cap('cruise', 0.20, abs(heading_err), abs(cmd_w)), eff_corr_speed)
            cmd_v = ramp_reference(self.previous_reference, target_cap, dt, self.acceleration, self.deceleration)
            self.previous_reference = cmd_v
            cmd_v, cmd_w = self._apply_wheel_budget(cmd_v, cmd_w)
            self._emit_command(cmd_v, cmd_w, target_cap, now, 'COAST')
            return

        # Camera sees the lane cleanly -> CASCADED Camera -> IMU control (zero Camera-vs-IMU fighting!)
        self.lane_lost_since = None
        err = clamp(self.lane_error, -1.0, 1.0)
        eff_err = 0.0 if abs(err) < self.error_deadband else err

        # Gently trim road_theta_ref (tightly capped to +/-4 deg so it can NEVER wind up and pull off-lane!)
        self.road_theta_ref = clamp(self.road_theta_ref - self.ki_heading_trim * eff_err * dt, -0.07, 0.07)

        # Outer loop (Camera): gentle near center, progressively stronger near borders to prevent tape touch.
        # During the first 0.15 s of launch, lock straight on IMU so both wheels break free symmetrically!
        launching = (self.start_motion_time is not None) and ((now - self.start_motion_time) < 0.15)
        if launching:
            desired_theta = self.road_theta_ref
            kp_eff = max(self.kp_heading, 4.0)
        else:
            border_boost = 1.0 + self.border_guard_gain * abs(eff_err)
            desired_theta = self.road_theta_ref + clamp(
                -(self.k_lat_angle * border_boost * eff_err + self.kd_lat_angle * self.d_lane_error),
                -self.max_desired_angle,
                self.max_desired_angle,
            )
            kp_eff = self.kp_heading

        # Inner loop (50 Hz IMU): rapidly track desired_theta with yaw-rate damping
        theta_err = wrap(desired_theta - self.theta)
        cmd_w = clamp(
            kp_eff * theta_err - self.kd_yaw_rate * self.yaw_rate,
            -self.max_cruise_yaw_rate,
            self.max_cruise_yaw_rate,
        )

        target_cap = self._compute_speed_cap('cruise', abs(eff_err), abs(wrap(self.theta - self.road_theta_ref)), abs(cmd_w))
        cmd_v = ramp_reference(self.previous_reference, target_cap, dt, self.acceleration, self.deceleration)
        self.previous_reference = cmd_v
        cmd_v, cmd_w = self._apply_wheel_budget(cmd_v, cmd_w)
        self._emit_command(cmd_v, cmd_w, target_cap, now, 'CRUISE')

    def _emit_command(self, v: float, w: float, target_cap: float, now: float, label: str) -> None:
        twist = Twist()
        twist.linear.x = float(v)
        twist.angular.z = float(w)
        self.cmd_pub.publish(twist)
        self._publish_telemetry(target_cap)

        if now - self.last_log_time >= 0.5:
            self.last_log_time = now
            tof_str = 'inf' if math.isinf(self.tof_range) else (f'{self.tof_range:.2f}m' if math.isfinite(self.tof_range) else 'nan')
            err_str = f'{self.lane_error:+.2f}' if (self.lane_detected and math.isfinite(self.lane_error)) else 'LOST'
            self.get_logger().info(
                f'[{label}] x={self.x:.2f}m y={self.y:+.2f}m th={math.degrees(self.theta):+.1f}deg '
                f'err={err_str} tof={tof_str} -> v={v:.2f} w={w:+.2f}'
            )

    def stop(self) -> None:
        self.cmd_pub.publish(Twist())


def main() -> None:
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = RealMissionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        time.sleep(0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
