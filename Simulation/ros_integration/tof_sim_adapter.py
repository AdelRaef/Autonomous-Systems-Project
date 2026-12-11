#!/usr/bin/env python3
"""Expose a single VL53L0X-like range value from Gazebo's narrow ray fan."""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range


class SimToFAdapter(Node):
    def __init__(self):
        super().__init__('tof_sim_adapter')
        self.publisher = self.create_publisher(Range, '/tof/range', 10)
        self.subscription = self.create_subscription(LaserScan, '/scan', self.receive, qos_profile_sensor_data)

    def receive(self, scan):
        msg = Range()
        msg.header = scan.header
        msg.radiation_type = Range.INFRARED
        msg.field_of_view = math.radians(25)
        msg.min_range = .05
        msg.max_range = 2.
        values = list(scan.ranges)
        if any(v < msg.min_range for v in values):
            msg.range = -math.inf
        else:
            valid = [v for v in values if math.isfinite(v) and msg.min_range <= v <= msg.max_range]
            if valid:
                msg.range = min(valid)
            elif values and all(v > msg.max_range for v in values):
                msg.range = math.inf
            else:
                msg.range = math.nan
        self.publisher.publish(msg)
