#!/usr/bin/env python3
"""Competition controller: adaptive speed, feedback control, and both missions."""
import math
import time

import rclpy
from geometry_msgs.msg import PointStamped, Pose2D, Twist
from collections import deque
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Range
from std_msgs.msg import Float32, Int32, String

from adaptive_speed import SpeedSettings, clamp, ramp_reference, target_speed
from lane_follower_imu import command_for, wrap
from lane_follower_speed import EncoderLaneFollower
from tof_sim_adapter import SimToFAdapter
from motor_limits import MOTOR_NOMINAL_RPM, wheel_rpm, clamp_twist, linear_limit
from wheel_feedback import DualWheelPI
from navigation_fusion import GyroCalibration, observed_y


def smoothstep(s):
    s = clamp(s, 0., 1.)
    return s**3 * (10 - 15*s + 6*s*s)


class MissionController(EncoderLaneFollower):
    def __init__(self):
        super().__init__()
        self.task = int(self.declare_parameter('task', 1).value)
        self.cruise = float(self.declare_parameter('cruise_speed', .55).value)
        self.switch_distance = float(self.declare_parameter('switch_distance', .60).value)
        if not .50 <= self.switch_distance <= 1.20:
            raise ValueError('switch_distance must be between 0.50 and 1.20 m')
        self.settings = SpeedSettings(**{name: float(self.declare_parameter(name, self.switch_distance + .60 if name == 'obstacle_slow_distance' else value).value)
                                          for name, value in vars(SpeedSettings()).items()})
        self.settings.validate(self.switch_distance)
        self.change_lookahead = float(self.declare_parameter('lane_change_lookahead', .15).value)
        self.change_steering_gain = float(self.declare_parameter('lane_change_steering_gain', 2.4).value)
        self.change_yaw_limit = float(self.declare_parameter('lane_change_yaw_limit', .65).value)
        if not (.10 <= self.change_lookahead <= .30 and 1.0 <= self.change_steering_gain <= 5.0 and .4 <= self.change_yaw_limit <= 1.5):
            raise ValueError('Lane-change steering parameters exceed simulation tuning limits')
        self.motor_rpm_limit = float(self.declare_parameter('motor_rpm_limit', 0.).value)
        if not 0. <= self.motor_rpm_limit <= MOTOR_NOMINAL_RPM:
            raise ValueError('motor_rpm_limit must be 0 (legacy ideal simulation) or between 0 and 250 RPM')
        if self.motor_rpm_limit:
            self.cruise = min(self.cruise, linear_limit(0., self.motor_rpm_limit))
        self.independent_wheel_control = bool(self.declare_parameter('independent_wheel_control', False).value)
        if self.independent_wheel_control and self.motor_rpm_limit <= 0.:
            raise ValueError('Independent wheel control requires motor_rpm_limit > 0')
        self.wheel_feedback = DualWheelPI()
        self.robust_navigation = bool(self.declare_parameter('robust_navigation',False).value)
        self.gyro_calibration = GyroCalibration()
        self.calibrated = not self.robust_navigation
        self.finish_observations = []
        self.pose_history = deque(maxlen=180)
        self.last_finish_time = -math.inf
        self.rearm_after_x = 0.
        self.simulate_range = bool(self.declare_parameter('simulate_range', True).value)
        if self.task not in (1, 2) or not .12 <= self.cruise <= 1.0:
            raise ValueError('Use task 1 or 2 and a cruise speed between 0.12 and 1.00 m/s')
        self.speed_controller.limit = self.cruise + .04
        self.speed_controller.acceleration = self.settings.acceleration
        self.speed_controller.deceleration = self.settings.deceleration
        # These are course starting coordinates. Start each mission from a fresh spawn.
        self.x = .2
        self.lane_center = 0. if self.task == 1 else -.2
        self.y = self.lane_center
        self.goal_x = 10.055  # rear edge clears the 10 m line
        self.mode = 'cruise'
        self.switches = 0
        self.armed = True
        self.detect_count = self.clear_count = 0
        self.range = math.nan
        self.range_time = -math.inf
        self.last_pose_stamp = None
        self.last_pose_speed = 0.
        self.previous_reference = 0.
        self.start_stamp = None
        self.completion_time = None
        self.left_gain_pub = self.create_publisher(Float32, '/mission/left_motor_gain', 10)
        self.right_gain_pub = self.create_publisher(Float32, '/mission/right_motor_gain', 10)
        self.wheel_rpm_pub = self.create_publisher(Float32, '/mission/commanded_peak_wheel_rpm', 10)
        self.measured_rpm_pub = self.create_publisher(Float32, '/mission/measured_peak_wheel_rpm', 10)
        self.finish_sub = self.create_subscription(PointStamped,'/lane/finish_distance',self.receive_finish,10)
        self.time_pub = self.create_publisher(Float32, '/mission/completion_time', 10)
        self.range_sub = self.create_subscription(Range, '/tof/range', self.receive_range, qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/mission/status', 10)
        self.pose_pub = self.create_publisher(Pose2D, '/mission/pose', 10)
        self.switch_pub = self.create_publisher(Int32, '/mission/lane_switches', 10)
        self.get_logger().info(f'Task {self.task}: adaptive cruise {self.cruise:.2f} m/s; starting from course spawn')

    def receive_imu(self,msg):
        if self.robust_navigation and not self.calibrated:
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            bias=self.gyro_calibration.observe(stamp,float(msg.angular_velocity.z),self.measured_left,self.measured_right)
            if bias is not None:
                self.estimator.gyro_bias=bias
                self.estimator.last_stamp=None
                self.calibrated=True
                self.get_logger().info(f'Gyro calibrated at rest: bias={bias:+.5f} rad/s')
        super().receive_imu(msg)

    def camera_consistent(self, heading, lane_center):
        if not all(map(math.isfinite,(self.camera_heading,self.error,heading))): return False
        if time.monotonic()-min(self.camera_time,self.error_time)>.6: return False
        if abs(wrap(self.camera_heading-heading))>.18 or abs(self.camera_heading)>.35: return False
        y=observed_y(self.error,self.camera_heading,lane_center)
        return abs(y-self.y)<.09 and abs(y-lane_center)<.09

    def receive_finish(self,msg):
        if not self.robust_navigation or not 8.35<self.x<9.75 or self.mode not in ('cruise','finish'): return
        d=float(msg.point.x)
        if not math.isfinite(d) or not .40<d<1.60 or not self.pose_history: return
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        t,x_at_capture=min(self.pose_history,key=lambda item:abs(item[0]-stamp))
        if abs(t-stamp)>.10: return
        estimate=10.-d
        correction=estimate-x_at_capture
        if abs(correction)>.30: return
        # Compare the visual measurement against pose at exposure time, not receipt time.
        self.finish_observations.append(correction)
        self.finish_observations=self.finish_observations[-5:]
        if len(self.finish_observations)>=3 and max(self.finish_observations)-min(self.finish_observations)<.08:
            correction=sorted(self.finish_observations)[len(self.finish_observations)//2]
            delta=clamp(.40*correction,-.04,.04)
            self.x+=delta
            self.pose_history=deque(((t,x+delta) for t,x in self.pose_history),maxlen=180)
            self.finish_observations.clear()
            if time.monotonic()-self.last_finish_time>1.:
                self.get_logger().info(f'Camera finish-distance correction: {correction:+.3f} m')
                self.last_finish_time=time.monotonic()

    def receive_range(self, msg):
        self.range = float(msg.range)
        self.range_time = time.monotonic()
        self.detect_count = self.detect_count + 1 if self.settings.emergency_stop_distance < self.range <= self.switch_distance else 0
        self.clear_count = self.clear_count + 1 if self.range > 1.5 else 0

    def receive_heading(self, msg):
        # The markings identify the road direction in normal tracking. During
        # a planned lane change or the final approach the gyro holds that reference.
        if self.mode in ('lane_change', 'recenter', 'finish') or self.robust_navigation:
            self.camera_heading = float(msg.data)
            self.camera_time = time.monotonic()
            if self.robust_navigation and self.estimator.heading is None:
                self.estimator.correct(self.camera_heading)
        else:
            super().receive_heading(msg)

    def receive_encoder(self, msg):
        super().receive_encoder(msg)
        velocities = dict(zip(msg.name, msg.velocity))
        speeds = [abs(velocities.get(name, math.nan))*60/(2*math.pi) for name in ('left_wheel_joint','right_wheel_joint')]
        if all(map(math.isfinite, speeds)):
            self.measured_rpm_pub.publish(Float32(data=float(max(speeds))))
        heading = self.estimator.heading
        if self.last_pose_stamp is not None and heading is not None:
            dt = self.encoder_stamp - self.last_pose_stamp
            if 0 < dt < .3 and math.isfinite(self.measured_speed):
                speed = .5 * (self.measured_speed + self.last_pose_speed)
                self.x += speed * math.cos(heading) * dt
                self.y -= speed * math.sin(heading) * dt
        self.pose_history.append((self.encoder_stamp,self.x))
        self.last_pose_stamp = self.encoder_stamp
        self.last_pose_speed = self.measured_speed if math.isfinite(self.measured_speed) else 0.

    def correct_lateral_position(self):
        # Camera ground projection at the image midpoint. Correct wheel/gyro
        # localization when the expected lane is confidently visible.
        if abs(self.camera_heading) > .35 or abs(self.error) > .6:
            return
        pitch = math.radians(25.22)
        lateral_at_lookahead = self.error * math.tan(math.radians(53.5/2)) * .135384 / math.sin(pitch)
        forward_lookahead = .135384 / math.tan(pitch) + .275961
        lateral_at_axle = lateral_at_lookahead + math.tan(self.camera_heading) * forward_lookahead + .000102
        observed_y = self.lane_center + lateral_at_axle * math.cos(self.camera_heading)
        if abs(observed_y - self.y) < .12 and abs(observed_y - self.lane_center) < .15:
            self.y += .12 * (observed_y - self.y)

    def change_mode(self, mode):
        if self.mode != mode:
            self.mode = mode
            self.get_logger().info(f'Mission: {mode}, x={self.x:.2f} m, y={self.y:.3f} m')
            if mode in ('finished', 'blocked', 'incomplete') and self.start_stamp is not None:
                elapsed = max(0., self.encoder_stamp-self.start_stamp)
                if mode == 'finished':
                    self.completion_time = elapsed
                    self.time_pub.publish(Float32(data=float(elapsed)))
                    self.get_logger().info(f'TASK {self.task} COMPLETE | Total completion time: {elapsed:.2f} s (simulation time)')
                else:
                    self.get_logger().warn(f'TASK {self.task} {mode.upper()} | Elapsed time: {elapsed:.2f} s (not completed)')

    def begin_switch(self):
        self.change_x = self.x
        self.change_y = self.y
        self.next_lane_y = -self.lane_center
        self.change_length = clamp(self.range - .25, .45, .90)
        self.change_stamp = self.encoder_stamp
        self.rearm_after_x=self.x+.325+self.range+.25
        self.armed = False
        self.get_logger().info(f'Obstacle detected at {self.range:.2f} m; switching lanes')
        self.change_mode('lane_change')

    def complete_switch(self):
        self.lane_center = self.next_lane_y
        self.switches += 1
        self.clear_count = self.detect_count = 0
        self.change_mode('cruise')

    def begin_recenter(self):
        self.recenter_x = self.x
        self.recenter_stamp = self.encoder_stamp
        self.lane_center = self.next_lane_y
        self.get_logger().info('Reached target lane; slowing down to reacquire camera lane and align')
        self.change_mode('recenter')

    def publish_state(self):
        heading = self.estimator.heading
        self.status_pub.publish(String(data=self.mode))
        self.pose_pub.publish(Pose2D(x=float(self.x), y=float(self.y), theta=-float(heading) if heading is not None else math.nan))
        self.switch_pub.publish(Int32(data=self.switches))

    def desired_command(self):
        now = time.monotonic()
        heading = self.estimator.heading
        self.publish_state()
        if not self.calibrated:
            return Twist(), math.nan
        if self.mode in ('finished', 'blocked', 'incomplete'):
            self.previous_reference = 0.
            return Twist(), math.nan
        if (heading is None or not math.isfinite(self.estimator.rate) or now-self.imu_time >= .3
                or now-self.encoder_time >= .3 or now-self.range_time >= .65 or math.isnan(self.range)):
            self.previous_reference = 0.
            return Twist(), math.nan
        if self.range <= self.settings.emergency_stop_distance:
            self.change_mode('blocked')
            return Twist(), math.nan
        if self.x >= self.goal_x - .005:
            self.change_mode('finished' if self.task == 1 or self.switches == 2 else 'incomplete')
            return Twist(), math.nan

        camera_cmd, camera_heading = super().desired_command()
        camera_valid = math.isfinite(camera_heading) and math.isfinite(self.error)

        if self.mode == 'cruise':
            if self.robust_navigation and camera_valid and self.camera_consistent(heading,self.lane_center):
                self.estimator.correct(self.camera_heading)
                heading=self.estimator.heading
            if not camera_valid:
                self.previous_reference = 0.
                return Twist(), math.nan
            if not self.robust_navigation or self.camera_consistent(heading,self.lane_center):
                self.correct_lateral_position()
            elif self.task==2 and not self.armed and self.x<self.rearm_after_x:
                cmd=Twist()
                cmd.angular.z=clamp(2.3*wrap(heading+math.atan2(self.lane_center-self.y,.25))-.12*self.estimator.rate,-.5,.5)
                return self.apply_reference(cmd,min(.20,self.settings.recenter_speed)),float(heading)
            if self.x >= self.goal_x - self.settings.finish_control_distance:
                self.change_mode('finish')
            elif self.task == 2 and self.switches < 2:
                if not self.armed and self.clear_count >= 3 and (not self.robust_navigation or self.x >= self.rearm_after_x):
                    self.armed = True
                if self.armed and self.detect_count >= 2:
                    if self.range < self.settings.close_obstacle_distance:
                        self.change_mode('blocked')
                        return Twist(), math.nan
                    self.begin_switch()

        if self.mode == 'lane_change':
            if (self.x >= self.change_x + self.change_length - .04
                    and abs(self.y - self.next_lane_y) < .025 and abs(heading) < .06
                    and (not self.robust_navigation or self.camera_consistent(heading,self.next_lane_y))):
                self.complete_switch()
            elif (self.x >= self.change_x + self.change_length + .10
                  and abs(self.y - self.next_lane_y) <= .06 and abs(heading) <= .35
                  and self.range > .45):
                self.begin_recenter()
            elif self.encoder_stamp - self.change_stamp > 18 or self.x > self.change_x + self.change_length + .45:
                self.get_logger().warn('Lane-change travel/time limit exceeded before safely reaching target lane')
                self.change_mode('blocked')
                return Twist(), math.nan
            else:
                lookahead = self.change_lookahead
                s = (self.x + lookahead - self.change_x) / self.change_length
                path_y = self.change_y + (self.next_lane_y - self.change_y) * smoothstep(s)
                path_heading = math.atan2(path_y - self.y, lookahead)
                path_error = wrap(path_heading + heading)
                cmd = Twist()
                cmd.angular.z = clamp(self.change_steering_gain*path_error - .10*self.estimator.rate, -self.change_yaw_limit, self.change_yaw_limit)
                cap = target_speed(self.cruise, 'lane_change', 0., path_error, cmd.angular.z,
                                   self.range, self.goal_x-self.x, self.switch_distance, self.settings)
                return self.apply_reference(cmd, cap), float(heading)

        if self.mode == 'recenter':
            # Reacquire only the expected lane, not the neighbouring pair.
            # Gyro/encoder bounds keep recovery local even if markings vanish.
            if (self.encoder_stamp-self.recenter_stamp > 12. or self.x-self.recenter_x > .55
                    or abs(self.y-self.lane_center) > .09 or abs(heading) > .45):
                self.get_logger().warn('Recenter could not safely reacquire the target lane')
                self.change_mode('blocked')
                return Twist(), math.nan
            camera_confirmed = (camera_valid and abs(wrap(self.camera_heading-heading)) < .15
                                and abs(self.error) < .45)
            if self.robust_navigation:
                camera_confirmed=camera_valid and self.camera_consistent(heading,self.lane_center)
            if camera_confirmed:
                self.correct_lateral_position()
                self.estimator.correct(self.camera_heading)
                heading = self.estimator.heading
            if (camera_confirmed and abs(self.y-self.lane_center) < .025
                    and abs(heading) < .06 and abs(self.error) < .20):
                self.complete_switch()
            else:
                # Track a point ahead of the target lane center while rolling.
                # Keep the gyro/encoder fallback slow until the camera is reliable.
                cmd = Twist()
                desired_yaw = math.atan2(self.lane_center-self.y, .24)
                path_error = wrap(heading + desired_yaw)
                cmd.angular.z = clamp(2.5*path_error - .12*self.estimator.rate, -.55, .55)
                cap = min(self.cruise, self.settings.recenter_speed,
                          self.settings.correction_speed, self.settings.lane_change_speed)
                if not camera_confirmed:
                    cap = min(cap, .06)
                if abs(heading) > .22 or abs(self.y-self.lane_center) > .06:
                    cap = min(cap, .08)
                if self.range <= self.settings.close_obstacle_distance:
                    cap = min(cap, self.settings.close_obstacle_speed)
                return self.apply_reference(cmd, cap), float(heading)

        if self.mode == 'finish':
            cmd = Twist()
            if self.robust_navigation and camera_valid and self.camera_consistent(heading,self.lane_center):
                self.estimator.correct(self.camera_heading)
                heading=self.estimator.heading
                self.correct_lateral_position()
            cmd.angular.z = clamp((1.8 if self.robust_navigation else .9)*heading + (2.6 if self.robust_navigation else 1.5)*(self.lane_center-self.y) - .10*self.estimator.rate, -.25, .25)
            cap = target_speed(self.cruise, 'finish', 0., heading, cmd.angular.z,
                               self.range, self.goal_x-self.x, self.switch_distance, self.settings)
            return self.apply_reference(cmd, cap), float(heading)

        # Camera/gyro steering on the selected lane, with independently scheduled speed.
        if not camera_valid:
            self.previous_reference = 0.
            return Twist(), math.nan
        cmd = command_for(self.error, heading, self.estimator.rate)
        cap = target_speed(self.cruise, 'cruise', self.error, heading, cmd.angular.z,
                           self.range, self.goal_x-self.x, self.switch_distance, self.settings)
        return self.apply_reference(cmd, cap), float(heading)

    def compute_control(self, desired, target, dt):
        if not self.independent_wheel_control:
            return super().compute_control(desired, target, dt)
        desired.linear.x, desired.angular.z = self.wheel_feedback.compute(target, desired.angular.z,
            self.measured_left, self.measured_right, dt, self.motor_rpm_limit)
        self.left_gain_pub.publish(Float32(data=float(self.wheel_feedback.left.gain)))
        self.right_gain_pub.publish(Float32(data=float(self.wheel_feedback.right.gain)))
        return desired

    def reset_control(self):
        super().reset_control()
        self.wheel_feedback.reset()

    def constrain_command(self, cmd):
        cmd.linear.x, cmd.angular.z = clamp_twist(cmd.linear.x, cmd.angular.z, self.motor_rpm_limit)
        self.speed_controller.previous_command = cmd.linear.x
        self.wheel_rpm_pub.publish(Float32(data=float(max(map(abs, wheel_rpm(cmd.linear.x,cmd.angular.z))))))
        return cmd

    def apply_reference(self, cmd, cap):
        cap = min(cap, linear_limit(cmd.angular.z, self.motor_rpm_limit))
        dt = self.encoder_stamp - self.control_stamp if self.control_stamp is not None else .1
        dt = clamp(dt, 0., .3)
        # Ramp ordinary speed changes; explicit safety stops still bypass this ramp.
        deceleration = self.settings.deceleration
        if self.mode == 'finish' or self.goal_x-self.x <= self.settings.finish_slow_distance:
            deceleration = min(deceleration, self.settings.finish_deceleration)
        self.speed_controller.deceleration = deceleration
        cmd.linear.x = ramp_reference(self.previous_reference, cap, dt, self.settings.acceleration, deceleration)
        self.previous_reference = cmd.linear.x
        self.speed_controller.limit = min(self.cruise+.04, cmd.linear.x+.025) if cmd.linear.x > 0 else 0.
        if self.start_stamp is None and (cmd.linear.x > 0. or abs(cmd.angular.z) > 1e-6):
            self.start_stamp = self.encoder_stamp
        return cmd


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    controller = MissionController()
    adapter = SimToFAdapter() if controller.simulate_range else None
    executor = SingleThreadedExecutor()
    executor.add_node(controller)
    if adapter:
        executor.add_node(adapter)
    try:
        executor.spin()
    except KeyboardInterrupt:
        if controller.start_stamp is not None and controller.mode not in ('finished', 'blocked', 'incomplete'):
            elapsed = max(0., controller.encoder_stamp-controller.start_stamp)
            controller.get_logger().warn(f'TASK {controller.task} CANCELLED | Elapsed time: {elapsed:.2f} s (not completed)')
    finally:
        if rclpy.ok():
            controller.stop()
            time.sleep(.1)
            executor.shutdown()
            controller.destroy_node()
            if adapter:
                adapter.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
