#!/usr/bin/env python3
"""Task 1: proportional steering from the normalized camera lane error."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32


def steering(error):
    cmd = Twist()
    if not math.isfinite(error):
        return cmd
    # Image coordinates increase to the right; positive ROS yaw turns left.
    cmd.angular.z = max(-0.5, min(0.5, -0.8 * error)) if abs(error) > .015 else 0.
    # Reacquire the lane heading before advancing on large errors.
    cmd.linear.x = 0.10 * max(0., 1. - abs(error) / .35)
    return cmd


class LaneFollower(Node):
    def __init__(self):
        super().__init__('lane_follower')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subscription = self.create_subscription(Float32, '/lane/error', self.receive, 10)
        self.last_error = math.nan
        self.last_update = -math.inf
        self.timer = self.create_timer(.1, self.update)
        self.get_logger().info('Lane following enabled; Ctrl+C to stop')

    def receive(self, msg):
        self.last_error = float(msg.data)
        self.last_update = time.monotonic()

    def update(self):
        error = self.last_error if time.monotonic() - self.last_update < .6 else math.nan
        self.publisher.publish(steering(error))

    def stop(self):
        self.publisher.publish(Twist())


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = LaneFollower()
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
