#!/usr/bin/env python3
"""Lightweight browser MJPEG viewer for ROS 2 Image topics (default http://<PI_IP>:8080/).

Matches the CLI interface expected by amr_full_system.launch.py and camera_perception.launch.py:
    python3 ~/mjpeg_viewer.py --topic /lane_debug_image --port 8080
"""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class FrameStore:
    def __init__(self):
        self.lock = threading.Lock()
        self.jpeg: bytes | None = None
        self.seq = 0

    def update(self, jpeg: bytes) -> None:
        with self.lock:
            self.jpeg = jpeg
            self.seq += 1

    def get(self):
        with self.lock:
            return self.jpeg, self.seq


def make_handler(store: FrameStore, topic: str):
    class MJPEGHandler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            return  # Keep terminal clean

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                html = (
                    f'<html><head><title>AMR Camera ({topic})</title></head>'
                    '<body style="margin:0;background:#111;display:flex;justify-content:center;align-items:center;height:100vh;">'
                    '<img src="/stream.mjpg" style="max-width:100%;max-height:100%;" />'
                    '</body></html>'
                ).encode('utf-8')
                self.send_response(200)
                self.send_header('Content-Type', 'text/html')
                self.send_header('Content-Length', str(len(html)))
                self.end_headers()
                self.wfile.write(html)
                return

            if self.path == '/stream.mjpg':
                self.send_response(200)
                self.send_header('Age', '0')
                self.send_header('Cache-Control', 'no-cache, private')
                self.send_header('Pragma', 'no-cache')
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
                self.end_headers()
                last_seq = -1
                try:
                    while True:
                        jpeg, seq = store.get()
                        if jpeg is None or seq == last_seq:
                            time.sleep(0.02)
                            continue
                        last_seq = seq
                        self.wfile.write(b'--FRAME\r\n')
                        self.wfile.write(b'Content-Type: image/jpeg\r\n')
                        self.wfile.write(f'Content-Length: {len(jpeg)}\r\n\r\n'.encode('ascii'))
                        self.wfile.write(jpeg)
                        self.wfile.write(b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    return

            self.send_error(404)

    return MJPEGHandler


class MJPEGViewerNode(Node):
    def __init__(self, topic: str, store: FrameStore, quality: int):
        super().__init__('mjpeg_viewer')
        self.bridge = CvBridge()
        self.store = store
        self.quality = quality
        self.create_subscription(Image, topic, self._on_image, qos_profile_sensor_data)
        self.get_logger().info(f'MJPEG viewer subscribed to {topic}')

    def _on_image(self, msg: Image) -> None:
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            ok, buf = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
            if ok:
                self.store.update(buf.tobytes())
        except Exception:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(description='Serve a ROS 2 Image topic as MJPEG over HTTP')
    parser.add_argument('--topic', default='/lane_debug_image')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--quality', type=int, default=75)
    args, _unknown = parser.parse_known_args()

    store = FrameStore()
    server = ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(store, args.topic))
    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()

    rclpy.init()
    node = MJPEGViewerNode(args.topic, store, args.quality)
    node.get_logger().info(f'Open http://<PI_IP>:{args.port}/ in your browser')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
