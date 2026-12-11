#!/usr/bin/env python3
"""Task 1: camera/IMU steering with wheel-encoder speed feedback."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32

from lane_follower_imu import IMULaneFollower


class SpeedPI:
    def __init__(self, kp=.35, ki=.25, limit=.15):
        self.kp = kp
        self.ki = ki
        self.limit = limit
        self.integral = 0.
        self.acceleration = math.inf
        self.deceleration = math.inf
        self.previous_command = 0.

    def reset(self):
        self.integral = 0.
        self.previous_command = 0.

    def compute(self, target, measured, dt):
        if target <= 0. or not all(math.isfinite(v) for v in (target, measured, dt)):
            self.reset()
            return 0.
        if not 0 <= dt <= .5:
            self.reset()
            dt = 0.
        error = target - measured
        candidate_integral = max(-.12, min(.12, self.integral + error * dt))
        raw = target + self.kp * error + self.ki * candidate_integral
        # Integrate only while unsaturated or moving back into the valid range.
        if 0 <= raw <= self.limit or (raw > self.limit and error < 0) or (raw < 0 and error > 0):
            self.integral = candidate_integral
        output = max(0., min(self.limit, target + self.kp * error + self.ki * self.integral))
        if math.isfinite(self.acceleration):
            output = min(output, self.previous_command+self.acceleration*dt)
        if math.isfinite(self.deceleration):
            output = max(output, self.previous_command-self.deceleration*dt)
        self.previous_command = output
        return output


class EncoderLaneFollower(IMULaneFollower):
    def __init__(self):
        super().__init__('lane_follower_speed')
        self.speed_controller = SpeedPI()
        self.measured_speed = math.nan
        self.measured_left = self.measured_right = math.nan
        self.encoder_time = -math.inf
        self.encoder_stamp = None
        self.control_stamp = None
        self.encoder_sub = self.create_subscription(JointState, '/joint_states', self.receive_encoder, qos_profile_sensor_data)
        self.reference_pub = self.create_publisher(Float32, '/lane/target_speed', 10)
        self.measured_pub = self.create_publisher(Float32, '/lane/measured_speed', 10)
        self.get_logger().info('Encoder speed feedback enabled; waiting for wheel states')

    def receive_encoder(self, msg):
        velocities = dict(zip(msg.name, msg.velocity))
        left = velocities.get('left_wheel_joint', math.nan)
        right = velocities.get('right_wheel_joint', math.nan)
        # Existing ROS joint velocities are rad/s; the measured tire radius is 34 mm.
        self.measured_left, self.measured_right = .034*left, .034*right
        self.measured_speed = (self.measured_left + self.measured_right) / 2
        self.encoder_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.encoder_time = time.monotonic()

    def compute_control(self, desired, target, dt):
        desired.linear.x = self.speed_controller.compute(target, self.measured_speed, dt)
        return desired

    def reset_control(self):
        self.speed_controller.reset()

    def constrain_command(self, cmd):
        return cmd

    def update(self):
        desired, heading = self.desired_command()
        target = desired.linear.x
        valid_encoder = math.isfinite(self.measured_speed) and time.monotonic() - self.encoder_time < .3
        if valid_encoder and math.isfinite(heading):
            dt = self.encoder_stamp - self.control_stamp if self.control_stamp is not None else 0.
            desired = self.compute_control(desired, target, dt)
            self.control_stamp = self.encoder_stamp
        else:
            desired = Twist()
            self.reset_control()
            self.control_stamp = None
            target = 0.
        desired = self.constrain_command(desired)
        self.publisher.publish(desired)
        self.diagnostic.publish(Float32(data=heading))
        self.reference_pub.publish(Float32(data=float(target)))
        self.measured_pub.publish(Float32(data=float(self.measured_speed) if valid_encoder else math.nan))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = EncoderLaneFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
            time.sleep(.1)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
