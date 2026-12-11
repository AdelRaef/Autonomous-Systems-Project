#!/usr/bin/env python3
"""Task 1: camera lateral feedback and MPU6050-compatible heading estimation."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

from lane_follower import steering


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class HeadingEstimator:
    """Estimate desired road heading relative to the robot from gyro and camera."""
    def __init__(self, correction_gain=.20, gyro_bias=0.):
        self.heading = None
        self.last_stamp = None
        self.rate = 0.
        self.correction_gain = correction_gain
        self.gyro_bias = gyro_bias

    def predict(self, stamp, gyro_z):
        if not math.isfinite(gyro_z):
            self.heading = None
            self.last_stamp = None
            self.rate = math.nan
            return
        rate = gyro_z - self.gyro_bias
        if self.last_stamp is not None:
            dt = stamp - self.last_stamp
            if 0 < dt <= .3 and self.heading is not None:
                # A positive robot yaw reduces the positive relative road heading.
                self.heading = wrap(self.heading - .5 * (self.rate + rate) * dt)
            elif dt < 0 or dt > .3:
                self.heading = None
        self.last_stamp = stamp
        self.rate = rate

    def correct(self, camera_heading):
        if not math.isfinite(camera_heading):
            return
        if self.heading is None:
            self.heading = camera_heading
        else:
            self.heading = wrap(self.heading + self.correction_gain * wrap(camera_heading - self.heading))


def command_for(error, heading, yaw_rate):
    if not all(math.isfinite(x) for x in (error, heading, yaw_rate)):
        return Twist()
    cmd = steering(error)
    heading_feedback = .45 * heading if abs(heading) > math.radians(.5) else 0.
    cmd.angular.z = max(-.5, min(.5, cmd.angular.z + heading_feedback - .10 * yaw_rate))
    cmd.linear.x = min(cmd.linear.x, .10 * max(0., 1. - abs(heading) / .35))
    return cmd


class IMULaneFollower(Node):
    def __init__(self, node_name='lane_follower_imu'):
        super().__init__(node_name)
        bias = float(self.declare_parameter('gyro_bias_z', 0.).value)
        self.estimator = HeadingEstimator(gyro_bias=bias)
        self.error = math.nan
        self.camera_heading = math.nan
        self.error_time = self.camera_time = self.imu_time = -math.inf
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.diagnostic = self.create_publisher(Float32, '/lane/fused_heading_error', 10)
        self.error_sub = self.create_subscription(Float32, '/lane/error', self.receive_error, 10)
        self.heading_sub = self.create_subscription(Float32, '/lane/heading_error', self.receive_heading, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu/data', self.receive_imu, qos_profile_sensor_data)
        self.timer = self.create_timer(.1, self.update)
        self.get_logger().info('IMU lane following enabled; waiting for camera and gyro data')

    def receive_error(self, msg):
        self.error = float(msg.data)
        self.error_time = time.monotonic()

    def receive_heading(self, msg):
        self.camera_heading = float(msg.data)
        self.camera_time = time.monotonic()
        self.estimator.correct(self.camera_heading)

    def receive_imu(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.estimator.predict(stamp, float(msg.angular_velocity.z))
        self.imu_time = time.monotonic()

    def desired_command(self):
        now = time.monotonic()
        heading = self.estimator.heading
        valid = (heading is not None and math.isfinite(self.camera_heading)
                 and now - self.error_time < .6 and now - self.camera_time < .6
                 and now - self.imu_time < .3)
        cmd = command_for(self.error, heading, self.estimator.rate) if valid else Twist()
        return cmd, float(heading) if valid else math.nan

    def update(self):
        cmd, heading = self.desired_command()
        self.publisher.publish(cmd)
        self.diagnostic.publish(Float32(data=heading))

    def stop(self):
        self.publisher.publish(Twist())


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = IMULaneFollower()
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
