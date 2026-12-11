#!/usr/bin/env python3
"""Task 1: detect the two dark lane boundaries in the simulated RGB camera."""
import sys

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from geometry_msgs.msg import PointStamped
from navigation_fusion import endpoint_world_distance


def detect_lane(image, camera_hfov_deg=53.5, endpoint_callback=None):
    height, width = image.shape[:2]
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    mask = cv2.inRange(gray, 0, 70)
    focal = width / (2 * np.tan(np.deg2rad(camera_hfov_deg / 2)))
    pitch = np.deg2rad(25.22)
    camera_height = .135384
    horizon = height / 2 - focal * np.tan(pitch)
    top, bottom = max(int(height * .08), int(np.ceil(horizon + 3))), int(height * .58)
    points = []
    for y in range(top, bottom):
        pixels = np.flatnonzero(mask[y])
        runs = np.split(pixels, np.where(np.diff(pixels) > 1)[0] + 1)
        runs = [run for run in runs if 1 <= len(run) <= width * 0.12]
        points.extend((y, run.mean()) for run in runs)
    overlay = image.copy()
    cv2.rectangle(overlay, (0, top), (width - 1, bottom), (0, 200, 255), 1)
    if len(points) < 12:
        cv2.putText(overlay, 'Lane not detected', (5, 20), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 255), 1)
        return overlay, None, None
    points = np.asarray(points)
    segments = cv2.HoughLinesP(mask[top:bottom], 1, np.pi / 180, 10, minLineLength=12, maxLineGap=8)
    lines = {}
    if segments is not None:
        for x1, y1, x2, y2 in segments[:, 0]:
            if abs(y2 - y1) < 8:
                continue
            slope = (x2 - x1) / (y2 - y1)
            if not .15 < abs(slope) < 8:
                continue
            intercept = x1 - slope * (y1 + top)
            inliers = points[np.abs(points[:, 1] - (slope * points[:, 0] + intercept)) < 5]
            if len(inliers) < 12 or np.ptp(inliers[:, 0]) < 10:
                continue
            side = 'left' if slope < 0 else 'right'
            if side not in lines or len(inliers) > lines[side][0]:
                lines[side] = (len(inliers), np.polyfit(inliers[:, 0], inliers[:, 1], 1))
    y = int(height * 0.50)
    if not lines:
        cv2.putText(overlay, 'Lane not detected', (5, 20), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 255), 1)
        return overlay, None, None
    for _, line in lines.values():
        cv2.line(overlay, (int(np.polyval(line, top)), top), (int(np.polyval(line, bottom)), bottom), (0, 255, 0), 2)
    # Project the fitted lines onto the horizontal ground plane. Lateral
    # coordinates increase to image-right, so ROS heading has the opposite sign.
    ys = np.array([top + .3 * (bottom - top), bottom - 1, y], dtype=float)
    v = (ys - height / 2) / focal
    down = np.sin(pitch) + v * np.cos(pitch)
    if np.any(down <= 0):
        return overlay, None, None
    forward = camera_height * (np.cos(pitch) - v * np.sin(pitch)) / down
    ground = {}
    for side, (_, line) in lines.items():
        lateral = camera_height * (np.polyval(line, ys) - width / 2) / (focal * down)
        slope = (lateral[1] - lateral[0]) / (forward[1] - forward[0])
        if not np.isfinite(slope) or abs(slope) > 1.5:
            return overlay, None, None
        ground[side] = (slope, lateral[2])
    headings = [-np.arctan(slope) for slope, _ in ground.values()]
    if len(headings) == 2 and abs(headings[0] - headings[1]) > .25:
        return overlay, None, None
    heading = float(np.mean(headings))
    if len(lines) == 2:
        xl, xr = [float(np.polyval(lines[side][1], y)) for side in ('left', 'right')]
        if xr <= xl:
            return overlay, None, None
        center = (xl + xr) / 2
    else:
        # Task 1 has straight boundaries 0.4 m apart. Infer the lane center
        # from one observed boundary using the calibrated camera ground plane.
        side, (slope, lateral) = next(iter(ground.items()))
        offset = (.2 if side == 'left' else -.2) * np.sqrt(1 + slope**2)
        center = width / 2 + (lateral + offset) * focal * down[2] / camera_height
        cv2.putText(overlay, 'One boundary: estimated', (5, 50), cv2.FONT_HERSHEY_SIMPLEX, .38, (0, 150, 255), 1)
    # Two independently observed, unclipped marking ends must agree in world x.
    if endpoint_callback is not None and len(lines)==2:
        distances=[]
        for _,line in lines.values():
            support=points[np.abs(points[:,1]-np.polyval(line,points[:,0]))<3.5]
            ys_support=np.unique(support[:,0]).astype(int)
            if len(ys_support)<12: break
            groups=np.split(ys_support,np.where(np.diff(ys_support)>3)[0]+1)
            group=max(groups,key=len)
            end=int(group[0])
            if end<=top+5 or len(group)<12: break
            # Near the finish, boundaries leave the image through its side edges.
            last_px=float(np.polyval(line,group[-1]))
            if group[-1]<bottom-10 and 10<last_px<width-10: break
            px=float(np.polyval(line,end))
            if not 8<px<width-8: break
            distances.append(endpoint_world_distance(end,px,height,width,heading,np.deg2rad(camera_hfov_deg)))
        if len(distances)==2 and all(np.isfinite(distances)) and abs(distances[0]-distances[1])<.08:
            d=float(np.mean(distances))
            if .40<d<1.60: endpoint_callback(d)
    if not np.isfinite(center) or abs(center - width / 2) > width:
        return overlay, None, None
    cv2.circle(overlay, (int(np.clip(center, 0, width - 1)), y), 5, (0, 255, 0), -1)
    cv2.circle(overlay, (width // 2, y), 3, (255, 0, 0), -1)
    error = (center - width / 2) / (width / 2)
    cv2.putText(overlay, f'Error: {error:+.3f}', (5, 20), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 150, 0), 1)
    cv2.putText(overlay, f'Heading: {np.rad2deg(heading):+.1f} deg', (5, 35), cv2.FONT_HERSHEY_SIMPLEX, .40, (0, 150, 0), 1)
    return overlay, float(error), heading


def detect(image, camera_hfov_deg=53.5):
    overlay, error, _ = detect_lane(image, camera_hfov_deg)
    return overlay, error


class LaneDetector(Node):
    def __init__(self):
        super().__init__('lane_detector')
        self.bridge = CvBridge()
        self.debug = self.create_publisher(Image, '/lane/debug_image', 10)
        self.error = self.create_publisher(Float32, '/lane/error', 10)
        self.heading = self.create_publisher(Float32, '/lane/heading_error', 10)
        self.finish = self.create_publisher(PointStamped, '/lane/finish_distance', 10)
        self.camera_hfov_deg = self.declare_parameter('camera_hfov_deg', 53.5).value
        self.subscription = self.create_subscription(Image, '/camera/image_raw', self.callback, qos_profile_sensor_data)
        self.last_error = None
        self.last_heading = None
        self.get_logger().info('Listening to /camera/image_raw')

    def callback(self, msg):
        endpoint=[]
        overlay, error, heading = detect_lane(self.bridge.imgmsg_to_cv2(msg, 'bgr8'), self.camera_hfov_deg, endpoint.append)
        if endpoint:
            measurement=PointStamped()
            measurement.header=msg.header
            measurement.point.x=endpoint[0]
            self.finish.publish(measurement)
        debug = self.bridge.cv2_to_imgmsg(overlay, 'bgr8')
        debug.header = msg.header
        self.debug.publish(debug)
        self.error.publish(Float32(data=error if error is not None else float('nan')))
        self.heading.publish(Float32(data=heading if heading is not None else float('nan')))
        if error is not None:
            self.last_error = error
            self.last_heading = heading


if __name__ == '__main__':
    check = '--check' in sys.argv
    rclpy.init(args=[arg for arg in sys.argv if arg != '--check'])
    node = LaneDetector()
    try:
        if check:
            import time
            deadline = time.monotonic() + 15
            while node.last_error is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.2)
            assert node.last_error is not None, 'No valid lane detection received'
            print(f'Live camera lane error: {node.last_error:+.3f}, heading error {np.rad2deg(node.last_heading):+.2f} deg')
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
