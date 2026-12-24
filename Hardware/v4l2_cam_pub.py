#!/usr/bin/env python3
"""Drop-in OV5647 V4L2 camera publisher for Ubuntu 24.04 + ROS 2 Jazzy (Raspberry Pi).

Supports:
  1. CSI OV5647 raw 10-bit packed Bayer (pGAA / SGBRG10P) via v4l2-ctl streaming
     with automatic /dev/v4l-subdev* exposure/gain setup, fast gray-world white
     balance, auto-brightness gain, and sRGB gamma LUT so the floor & black tape
     have crisp contrast for lane_detector_node.
  2. Standard V4L2 / USB cameras via OpenCV VideoCapture fallback.

Publishes:
  /camera/image_raw  sensor_msgs/Image (bgr8, 640x480, qos_profile_sensor_data)
"""

import argparse
import glob
import re
import subprocess
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def _probe_v4l2_format(device: str, width: int, height: int, pixfmt: str):
    """Configure V4L2 format and parse actual width, height, bytesperline, sizeimage."""
    subprocess.run(
        [
            'v4l2-ctl', '-d', device,
            f'--set-fmt-video=width={width},height={height},pixelformat={pixfmt}',
        ],
        check=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    out = subprocess.check_output(
        ['v4l2-ctl', '-d', device, '--get-fmt-video'],
        text=True,
        stderr=subprocess.STDOUT,
    )
    m_wh = re.search(r'Width/Height\s*:\s*(\d+)/(\d+)', out)
    m_bpl = re.search(r'Bytes per Line\s*:\s*(\d+)', out)
    m_sz = re.search(r'Size Image\s*:\s*(\d+)', out)
    m_fmt = re.search(r"Pixel Format\s*:\s*'([^']+)'", out)
    if not (m_wh and m_bpl and m_sz and m_fmt):
        raise RuntimeError(f'Could not parse v4l2-ctl format output:\n{out}')
    return (
        int(m_wh.group(1)),
        int(m_wh.group(2)),
        int(m_bpl.group(1)),
        int(m_sz.group(1)),
        m_fmt.group(1),
    )


def _find_sensor_subdev(device: str) -> str | None:
    """Find the /dev/v4l-subdev* node that exposes OV5647 exposure/analogue_gain controls."""
    for candidate in sorted(glob.glob('/dev/v4l-subdev*')) + [device]:
        res = subprocess.run(
            ['v4l2-ctl', '-d', candidate, '--list-ctrls'],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
        )
        if res.returncode == 0 and 'exposure' in res.stdout and 'analogue_gain' in res.stdout:
            return candidate
    return None


def _set_sensor_exposure(subdev: str | None, exposure: int, analogue_gain: int) -> None:
    if not subdev:
        return
    subprocess.run(
        ['v4l2-ctl', '-d', subdev, f'--set-ctrl=exposure={exposure},analogue_gain={analogue_gain}'],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )


def _unpack_raw10_pgaa(raw_bytes: bytes, width: int, height: int, bpl: int) -> np.ndarray:
    """Unpack MIPI CSI-2 RAW10 (pGAA / SGBRG10P): every 5 bytes hold 4 pixels' MSBs + 1 LSB byte."""
    arr = np.frombuffer(raw_bytes, dtype=np.uint8)
    rows = arr[: height * bpl].reshape(height, bpl)
    packed_bytes = (width // 4) * 5
    groups = rows[:, :packed_bytes].reshape(height, width // 4, 5)
    return groups[:, :, :4].reshape(height, width)


def _read_exact(pipe, nbytes: int) -> bytes | None:
    chunks = []
    remaining = nbytes
    while remaining > 0:
        chunk = pipe.read(remaining)
        if not chunk:
            return None
        chunks.append(chunk)
        remaining -= len(chunk)
    return b''.join(chunks)


def _build_gamma_lut(gamma: float = 2.2) -> np.ndarray:
    x = np.arange(256, dtype=np.float32) / 255.0
    return np.clip(np.round(np.power(x, 1.0 / gamma) * 255.0), 0, 255).astype(np.uint8)


class V4L2CamPublisher(Node):
    def __init__(
        self,
        device: str,
        width: int,
        height: int,
        topic: str,
        fps: float,
        exposure: int,
        analogue_gain: int,
        target_luma: float,
        rotate_180: bool,
    ):
        super().__init__('v4l2_cam_pub')
        self.device = device
        self.req_w = width
        self.req_h = height
        self.fps = fps
        self.exposure = exposure
        self.analogue_gain = analogue_gain
        self.target_luma = target_luma
        self.rotate_180 = rotate_180
        self.gamma_lut = _build_gamma_lut(2.2)
        self.soft_gain = 1.0
        self.wb_gains = np.array([1.25, 0.90, 1.25], dtype=np.float32)  # initial B, G, R balance
        self.frame_idx = 0

        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, topic, qos_profile_sensor_data)
        self.proc = None
        self.cap = None
        self.mode = None
        self.subdev = None

        try:
            w, h, bpl, sz, fmt = _probe_v4l2_format(device, width, height, 'pGAA')
            if fmt == 'pGAA':
                self.w, self.h, self.bpl, self.sz = w, h, bpl, sz
                self.subdev = _find_sensor_subdev(device)
                _set_sensor_exposure(self.subdev, self.exposure, self.analogue_gain)
                self.proc = subprocess.Popen(
                    [
                        'v4l2-ctl', '-d', device,
                        '--stream-mmap=3',
                        '--stream-to=-',
                    ],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    bufsize=self.sz * 2,
                )
                self.mode = 'pGAA'
                self.get_logger().info(
                    f'Streaming OV5647 pGAA from {device} ({w}x{h}, subdev={self.subdev}, '
                    f'exp={self.exposure}, gain={self.analogue_gain}) -> {topic}'
                )
        except Exception as exc:
            self.get_logger().warn(f'pGAA CSI mode unavailable ({exc}); trying standard OpenCV V4L2...')

        if self.mode is None:
            cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap = cv2.VideoCapture(0)
            if not cap.isOpened():
                raise RuntimeError(f'Could not open camera {device}')
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            cap.set(cv2.CAP_PROP_FPS, fps)
            self.cap = cap
            self.mode = 'opencv'
            self.get_logger().info(f'Streaming OpenCV V4L2 from {device} ({width}x{height}) -> {topic}')

    def _develop_raw_bgr(self, bayer: np.ndarray) -> np.ndarray:
        """Fast ISP pipeline for raw 8-bit OV5647 Bayer: demosaic -> WB -> auto-gain -> gamma."""
        bgr = cv2.cvtColor(bayer, cv2.COLOR_BAYER_GB2BGR)

        # Update smooth auto-gain & gray-world white balance every 10 frames (very low CPU)
        if self.frame_idx % 10 == 0:
            small = bgr[::8, ::8]
            means = small.mean(axis=(0, 1)).astype(np.float32) + 1e-3  # B, G, R
            gray_mean = float(means.mean())
            if gray_mean > 0.5:
                # Gently adjust hardware exposure first if way too dark/bright
                if self.subdev is not None:
                    if gray_mean < 20.0 and self.analogue_gain < 900:
                        self.analogue_gain = min(900, int(self.analogue_gain * 1.4) + 30)
                        self.exposure = min(1800, int(self.exposure * 1.2) + 50)
                        _set_sensor_exposure(self.subdev, self.exposure, self.analogue_gain)
                    elif gray_mean > 150.0 and self.analogue_gain > 32:
                        self.analogue_gain = max(32, int(self.analogue_gain * 0.8))
                        _set_sensor_exposure(self.subdev, self.exposure, self.analogue_gain)

                # Linear-space target ~65 maps to ~135 after gamma 2.2
                desired_gain = float(np.clip(self.target_luma / gray_mean, 0.5, 16.0))
                self.soft_gain = 0.7 * self.soft_gain + 0.3 * desired_gain

                wb = gray_mean / means
                wb = np.clip(wb, 0.6, 2.2)
                self.wb_gains = 0.7 * self.wb_gains + 0.3 * wb

        self.frame_idx += 1

        # Apply combined WB + software gain, then sRGB gamma LUT
        scale = self.wb_gains * self.soft_gain
        developed = np.empty_like(bgr)
        for ch in range(3):
            developed[:, :, ch] = cv2.convertScaleAbs(bgr[:, :, ch], alpha=float(scale[ch]), beta=0)
        return cv2.LUT(developed, self.gamma_lut)

    def spin_frames(self) -> None:
        while rclpy.ok():
            if self.mode == 'pGAA':
                raw = _read_exact(self.proc.stdout, self.sz)
                if raw is None:
                    self.get_logger().error('v4l2-ctl stream ended unexpectedly.')
                    break
                bayer = _unpack_raw10_pgaa(raw, self.w, self.h, self.bpl)
                frame = self._develop_raw_bgr(bayer)
            else:
                ok, frame = self.cap.read()
                if not ok:
                    time.sleep(0.01)
                    continue

            if (frame.shape[1], frame.shape[0]) != (self.req_w, self.req_h):
                frame = cv2.resize(frame, (self.req_w, self.req_h), interpolation=cv2.INTER_AREA)
            if self.rotate_180:
                frame = cv2.rotate(frame, cv2.ROTATE_180)

            msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'camera_link'
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.0)

    def close(self) -> None:
        if self.proc is not None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()
            self.proc = None
        if self.cap is not None:
            self.cap.release()
            self.cap = None


def main() -> None:
    parser = argparse.ArgumentParser(description='Publish /camera/image_raw from V4L2 / OV5647')
    parser.add_argument('--device', default='/dev/video0')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=float, default=30.0)
    parser.add_argument('--exposure', type=int, default=1200)
    parser.add_argument('--analogue-gain', type=int, default=320)
    parser.add_argument('--target-luma', type=float, default=65.0)
    parser.add_argument('--rotate-180', action='store_true')
    parser.add_argument('--topic', default='/camera/image_raw')
    args, _unknown = parser.parse_known_args()

    rclpy.init()
    node = V4L2CamPublisher(
        args.device,
        args.width,
        args.height,
        args.topic,
        args.fps,
        args.exposure,
        args.analogue_gain,
        args.target_luma,
        args.rotate_180,
    )
    try:
        node.spin_frames()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
