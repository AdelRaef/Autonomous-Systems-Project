#!/usr/bin/env python3
"""Record Task 1 controller performance for 20 seconds of simulation time."""
import csv
import math
from pathlib import Path
import statistics
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32


class Recorder(Node):
    def __init__(self):
        super().__init__('lane_test_recorder')
        self.clock = None
        self.error = None
        self.error_received = -math.inf
        self.command = Twist()
        self.odom = None
        self.target_speed = self.measured_speed = self.heading = math.nan
        self.start = None
        self.rows = []
        self.create_subscription(Clock, '/clock', self.clock_cb, qos_profile_sensor_data)
        self.create_subscription(Float32, '/lane/error', self.error_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self.command_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, qos_profile_sensor_data)
        self.create_subscription(Float32, '/lane/target_speed', lambda msg: setattr(self, 'target_speed', msg.data), 10)
        self.create_subscription(Float32, '/lane/measured_speed', lambda msg: setattr(self, 'measured_speed', msg.data), 10)
        self.create_subscription(Float32, '/lane/fused_heading_error', lambda msg: setattr(self, 'heading', msg.data), 10)
        self.create_timer(.1, self.sample)
        self.get_logger().info('Waiting for the first nonzero steering or forward command...')

    def clock_cb(self, msg):
        self.clock = msg.clock.sec + msg.clock.nanosec * 1e-9

    def error_cb(self, msg):
        self.error = float(msg.data)
        self.error_received = time.monotonic()

    def command_cb(self, msg):
        self.command = msg
        if self.start is None and self.clock is not None and (abs(msg.linear.x) > 1e-5 or abs(msg.angular.z) > 1e-5):
            self.start = self.clock
            self.get_logger().info('Recording started; leave the controller running for 20 simulated seconds.')

    def odom_cb(self, msg):
        self.odom = msg.pose.pose.position

    def sample(self):
        if self.start is None or self.clock is None:
            return
        elapsed = self.clock - self.start
        if self.rows and elapsed <= self.rows[-1][0]:
            return
        valid = self.error is not None and math.isfinite(self.error) and time.monotonic() - self.error_received < .6
        self.rows.append((elapsed, self.error if valid else math.nan, self.command.linear.x,
                          self.command.angular.z, self.odom.x if self.odom else math.nan,
                          self.odom.y if self.odom else math.nan, self.target_speed, self.measured_speed, self.heading))

    def save(self):
        if not self.rows:
            print('No test samples recorded.')
            return
        folder = Path(__file__).resolve().parent / 'validation'
        folder.mkdir(exist_ok=True)
        path = folder / ('lane_test_' + time.strftime('%Y%m%d_%H%M%S') + '.csv')
        with path.open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['sim_time_s', 'normalized_error', 'linear_m_s', 'angular_rad_s', 'odom_x_m', 'odom_y_m', 'target_speed_m_s', 'measured_speed_m_s', 'fused_heading_rad'])
            writer.writerows(self.rows)
        valid = [abs(row[1]) for row in self.rows if math.isfinite(row[1])]
        print(f'Saved {path}')
        print(f'Valid samples: {len(valid)}/{len(self.rows)}')
        if valid:
            print(f'Mean absolute error: {statistics.mean(valid):.4f}, maximum: {max(valid):.4f}')
        print('Stop the lane follower with Ctrl+C in its own terminal.')


if __name__ == '__main__':
    rclpy.init()
    node = Recorder()
    try:
        while rclpy.ok() and (node.start is None or not node.rows or node.rows[-1][0] < 20):
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
