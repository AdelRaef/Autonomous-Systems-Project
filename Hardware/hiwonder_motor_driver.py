#!/usr/bin/env python3
"""Low-level ROS 2 motor driver node for Raspberry Pi + Hiwonder 4-ch I2C board (0x34).

Architecture:
- Runs directly on the Raspberry Pi alongside high-level ROS 2 nodes
  (lane_detector.py, mission_controller.py, IMU 0x68 node, ToF 0x29 node).
- Subscribes to velocity commands (geometry_msgs/Twist) and converts (v, w)
  to left/right wheel commands for the differential-drive AMR.
- Communicates with the Hiwonder motor driver board over I2C bus 1 (0x34),
  protected by an inter-process lock so it shares the bus safely with
  the VL53L0X ToF (0x29) and MPU6050 IMU (0x68).
- Reads quadrature wheel encoder counts from the Hiwonder board and publishes
  sensor_msgs/JointState on /joint_states (left_wheel_joint, right_wheel_joint)
  so mission_controller.py receives real wheel velocities in rad/s.
"""

from contextlib import contextmanager
import ctypes
import math
import os
import struct
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

try:
    import fcntl
except ImportError:  # Windows fallback for offline syntax/unit checks
    fcntl = None

try:
    from smbus2 import SMBus, i2c_msg
except ImportError:
    SMBus = None
    i2c_msg = None


# Linux kernel I2C_RDWR ioctl constants & structures (used automatically if smbus2 is not installed)
_I2C_RDWR = 0x0707
_I2C_M_RD = 0x0001


class _LinuxI2CMsg(ctypes.Structure):
    _fields_ = [
        ('addr', ctypes.c_uint16),
        ('flags', ctypes.c_uint16),
        ('len', ctypes.c_uint16),
        ('buf', ctypes.POINTER(ctypes.c_uint8)),
    ]


class _LinuxI2CRdwrData(ctypes.Structure):
    _fields_ = [
        ('msgs', ctypes.POINTER(_LinuxI2CMsg)),
        ('nmsgs', ctypes.c_uint32),
    ]


# =============================================================================
# ROS 2 TOPIC NAMES (edit here if your project uses different topic names)
# =============================================================================
CMD_VEL_TOPIC = '/cmd_vel'            # <-- PUT YOUR PROJECT'S VELOCITY COMMAND TOPIC NAME HERE
JOINT_STATES_TOPIC = '/joint_states'  # <-- Wheel encoder feedback topic expected by mission_controller.py

# =============================================================================
# HIWONDER 4-CHANNEL I2C MOTOR DRIVER REGISTER MAP (Address: 0x34)
# =============================================================================
HIWONDER_I2C_BUS = 1
HIWONDER_I2C_ADDR = 0x34

REG_MOTOR_TYPE = 0x14              # 1 byte: 0=None, 1=TT, 2=N20, 3=JGB37-520 (110 RPM)
REG_ENCODER_POLARITY = 0x15        # 1 byte: 0=normal, 1=reversed
REG_FIXED_PWM = 0x1F               # 4 signed int8 bytes: open-loop PWM duty [-100, 100]
REG_FIXED_SPEED = 0x33             # 4 signed int8 bytes: closed-loop speed (pulses / 10 ms)
REG_ENCODER_TOTAL = 0x3C           # 16 bytes: 4 x int32 little-endian cumulative encoder ticks

# Motor type codes supported by the Hiwonder board firmware
MOTOR_TYPE_WITHOUT_ENCODER = 0
MOTOR_TYPE_TT = 1
MOTOR_TYPE_N20 = 2
MOTOR_TYPE_JGB37_520 = 3

# Shared lock file so Motor (0x34), ToF (0x29), and IMU (0x68) processes do not collide on I2C bus 1
I2C_LOCK_PATH = '/tmp/amr_i2c_bus1.lock'

# =============================================================================
# VEHICLE GEOMETRY (physical hardware with 130 mm wheels)
# =============================================================================
DEFAULT_WHEEL_RADIUS_M = 0.065     # 130 mm wheel diameter -> 0.065 m radius
DEFAULT_TRACK_WIDTH_M = 0.20849    # Rear wheel center separation (re-measure if hub spacing changed)
DEFAULT_MOTOR_RPM_LIMIT = 220.0    # Validated loaded RPM limit (250 RPM nominal no-load)


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def to_int8_byte(value: int) -> int:
    """Convert a signed integer in [-128, 127] to an unsigned byte [0, 255] for I2C."""
    clamped = max(-128, min(127, int(round(value))))
    return clamped & 0xFF


def diff_drive_wheel_rad_s(
    linear_x: float,
    angular_z: float,
    wheel_radius_m: float,
    track_width_m: float,
    max_wheel_rpm: float,
) -> tuple[float, float]:
    """Convert body Twist (v [m/s], w [rad/s]) to wheel angular speeds (rad/s).

    Preserves turning curvature if either wheel exceeds max_wheel_rpm, matching
    Simulation/ros_integration/motor_limits.py.
    """
    v_left = linear_x - 0.5 * track_width_m * angular_z
    v_right = linear_x + 0.5 * track_width_m * angular_z

    w_left = v_left / wheel_radius_m
    w_right = v_right / wheel_radius_m

    if max_wheel_rpm > 0.0:
        max_rad_s = max_wheel_rpm * (2.0 * math.pi / 60.0)
        peak = max(abs(w_left), abs(w_right))
        if peak > max_rad_s:
            scale = max_rad_s / peak
            w_left *= scale
            w_right *= scale

    return w_left, w_right


class HiwonderI2CInterface:
    """Thread- and process-safe I2C driver for the Hiwonder 0x34 motor board."""

    def __init__(
        self,
        bus_id: int = HIWONDER_I2C_BUS,
        address: int = HIWONDER_I2C_ADDR,
        motor_type: int = MOTOR_TYPE_JGB37_520,
        encoder_polarity: int = 0,
        control_mode: str = 'speed',
        lock_path: str = I2C_LOCK_PATH,
        dry_run: bool = False,
    ):
        self.bus_id = bus_id
        self.address = address
        self.motor_type = motor_type
        self.encoder_polarity = encoder_polarity
        self.control_mode = control_mode
        self.lock_path = lock_path
        self.dry_run = dry_run
        self._thread_lock = threading.Lock()
        self._lock_file = None
        self._bus = None
        self._fd = None

        if not self.dry_run:
            if fcntl is not None and self.lock_path:
                self._lock_file = open(self.lock_path, 'a+')
            if SMBus is not None and i2c_msg is not None:
                self._bus = SMBus(self.bus_id)
            elif fcntl is not None:
                # Zero-dependency fallback directly using Linux /dev/i2c-<bus> I2C_RDWR ioctl
                self._fd = os.open(f'/dev/i2c-{self.bus_id}', os.O_RDWR)
            else:
                raise RuntimeError('Neither smbus2 nor Linux fcntl I2C support is available on this OS.')
            self.configure_board()

    @contextmanager
    def _bus_guard(self):
        """Serialize access across threads and across ROS 2 nodes sharing I2C bus 1."""
        with self._thread_lock:
            if self._lock_file is not None and fcntl is not None:
                fcntl.flock(self._lock_file.fileno(), fcntl.LOCK_EX)
            try:
                yield
            finally:
                if self._lock_file is not None and fcntl is not None:
                    fcntl.flock(self._lock_file.fileno(), fcntl.LOCK_UN)

    def _write_register(self, register: int, payload: list[int]) -> None:
        if self.dry_run:
            return
        data = [register & 0xFF] + [b & 0xFF for b in payload]
        with self._bus_guard():
            if self._bus is not None:
                msg = i2c_msg.write(self.address, data)
                self._bus.i2c_rdwr(msg)
            else:
                buf = (ctypes.c_uint8 * len(data))(*data)
                msg = _LinuxI2CMsg(addr=self.address, flags=0, len=len(data), buf=buf)
                ioctl_data = _LinuxI2CRdwrData(msgs=ctypes.pointer(msg), nmsgs=1)
                fcntl.ioctl(self._fd, _I2C_RDWR, ioctl_data)

    def _read_register(self, register: int, num_bytes: int) -> bytes:
        if self.dry_run:
            return bytes(num_bytes)
        with self._bus_guard():
            if self._bus is not None:
                write_part = i2c_msg.write(self.address, [register & 0xFF])
                read_part = i2c_msg.read(self.address, num_bytes)
                self._bus.i2c_rdwr(write_part, read_part)
                return bytes(read_part)
            reg_buf = (ctypes.c_uint8 * 1)(register & 0xFF)
            rx_buf = (ctypes.c_uint8 * num_bytes)()
            msgs = (_LinuxI2CMsg * 2)(
                _LinuxI2CMsg(addr=self.address, flags=0, len=1, buf=reg_buf),
                _LinuxI2CMsg(addr=self.address, flags=_I2C_M_RD, len=num_bytes, buf=rx_buf),
            )
            ioctl_data = _LinuxI2CRdwrData(msgs=msgs, nmsgs=2)
            fcntl.ioctl(self._fd, _I2C_RDWR, ioctl_data)
            return bytes(rx_buf)

    def configure_board(self) -> None:
        """Initialize motor type and encoder polarity registers on startup."""
        self._write_register(REG_MOTOR_TYPE, [int(self.motor_type) & 0xFF])
        time.sleep(0.01)
        self._write_register(REG_ENCODER_POLARITY, [int(self.encoder_polarity) & 0xFF])
        time.sleep(0.01)
        self.stop_all()

    def set_fixed_speed(self, speeds_4ch: list[int]) -> None:
        """Write 4 signed closed-loop speed targets (pulses per 10 ms) to 0x33."""
        if len(speeds_4ch) != 4:
            raise ValueError('Hiwonder driver requires exactly 4 motor channel values')
        payload = [to_int8_byte(clamp(s, -100, 100)) for s in speeds_4ch]
        self._write_register(REG_FIXED_SPEED, payload)

    def set_fixed_pwm(self, pwms_4ch: list[int]) -> None:
        """Write 4 signed open-loop PWM duty cycles [-100, 100] to 0x1F."""
        if len(pwms_4ch) != 4:
            raise ValueError('Hiwonder driver requires exactly 4 motor channel values')
        payload = [to_int8_byte(clamp(p, -100, 100)) for p in pwms_4ch]
        self._write_register(REG_FIXED_PWM, payload)

    def read_encoders(self) -> tuple[int, int, int, int]:
        """Read cumulative signed 32-bit encoder counts for channels [M1, M2, M3, M4]."""
        raw = self._read_register(REG_ENCODER_TOTAL, 16)
        return struct.unpack('<4i', raw)

    def stop_all(self) -> None:
        """Immediately zero all 4 motor channels using ONLY the active control mode.

        Never mix 0x1F (PWM) and 0x33 (closed-loop speed) writes on the Hiwonder
        board, as switching into 0x33 activates the onboard STM32 PID loop.
        """
        if self.control_mode == 'speed':
            self.set_fixed_speed([0, 0, 0, 0])
        else:
            self.set_fixed_pwm([0, 0, 0, 0])

    def close(self) -> None:
        try:
            self.stop_all()
        except OSError:
            pass
        if self._bus is not None:
            self._bus.close()
            self._bus = None
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None
        if self._lock_file is not None:
            self._lock_file.close()
            self._lock_file = None


class HiwonderMotorDriverNode(Node):
    """ROS 2 node bridging /cmd_vel -> Hiwonder 0x34 and encoders -> /joint_states."""

    def __init__(self):
        super().__init__('hiwonder_motor_driver')

        # --- Topics ---
        self.cmd_vel_topic = str(
            self.declare_parameter('cmd_vel_topic', CMD_VEL_TOPIC).value  # <-- PUT YOUR TOPIC NAME IN CMD_VEL_TOPIC ABOVE OR OVERRIDE VIA PARAM
        )
        self.joint_states_topic = str(
            self.declare_parameter('joint_states_topic', JOINT_STATES_TOPIC).value
        )

        # --- I2C & Hiwonder Hardware Parameters ---
        self.i2c_bus = int(self.declare_parameter('i2c_bus', HIWONDER_I2C_BUS).value)
        self.i2c_address = int(self.declare_parameter('i2c_address', HIWONDER_I2C_ADDR).value)
        self.motor_type = int(self.declare_parameter('motor_type', MOTOR_TYPE_JGB37_520).value)
        self.encoder_polarity = int(self.declare_parameter('encoder_polarity', 0).value)
        self.dry_run = bool(self.declare_parameter('dry_run', False).value)

        # Control mode:
        #   'speed' (DEFAULT, verified smooth on Hiwonder 0x34) -> writes closed-loop
        #              speed (ticks / 10 ms) to 0x33 with motor_type=3.
        #              When running mission_controller.py, pass -p independent_wheel_control:=false
        #              so two wheel PI loops do not fight in series.
        #   'pwm'   -> writes open-loop duty [-100, 100] to 0x1F.
        self.control_mode = str(self.declare_parameter('control_mode', 'speed').value).lower()
        if self.control_mode not in ('pwm', 'speed'):
            raise ValueError("control_mode must be 'pwm' or 'speed'")

        # --- Motor Channel Mapping (0-indexed: 0=M1, 1=M2, 2=M3, 3=M4) ---
        self.left_channel = int(self.declare_parameter('left_motor_channel', 0).value)
        self.right_channel = int(self.declare_parameter('right_motor_channel', 1).value)
        if not (0 <= self.left_channel <= 3 and 0 <= self.right_channel <= 3) or self.left_channel == self.right_channel:
            raise ValueError('left_motor_channel and right_motor_channel must be distinct integers in [0, 3]')
        # Flip sign to -1 if a motor or encoder spins opposite to forward robot motion
        self.left_motor_sign = int(self.declare_parameter('left_motor_sign', -1).value)
        self.right_motor_sign = int(self.declare_parameter('right_motor_sign', -1).value)
        self.left_encoder_sign = int(self.declare_parameter('left_encoder_sign', -1).value)
        self.right_encoder_sign = int(self.declare_parameter('right_encoder_sign', -1).value)

        # --- Vehicle Kinematics & Motor Calibration ---
        self.wheel_radius_m = float(self.declare_parameter('wheel_radius_m', DEFAULT_WHEEL_RADIUS_M).value)
        self.track_width_m = float(self.declare_parameter('track_width_m', DEFAULT_TRACK_WIDTH_M).value)
        self.max_wheel_rpm = float(self.declare_parameter('max_wheel_rpm', DEFAULT_MOTOR_RPM_LIMIT).value)
        # Measure on your physical GA25-370 motors:
        #   ticks_per_rev = (encoder_PPR * 4_quadrature) * gear_ratio
        #   Example for 11 PPR Hall encoder + 34:1 gearbox -> 11 * 4 * 34 = 1496 ticks/wheel rev
        self.encoder_ticks_per_rev = float(
            self.declare_parameter('encoder_ticks_per_rev', 1496.0).value
        )
        # For 'pwm' mode: PWM duty % corresponding to max_wheel_rpm under robot load
        self.max_pwm = int(self.declare_parameter('max_pwm', 100).value)
        # Minimum PWM deadband to overcome static friction when command is non-zero (0 disables)
        self.min_pwm_deadband = int(self.declare_parameter('min_pwm_deadband', 0).value)

        # --- Timing & Watchdog ---
        self.control_rate_hz = float(self.declare_parameter('control_rate_hz', 50.0).value)
        self.cmd_timeout_sec = float(self.declare_parameter('cmd_timeout_sec', 0.5).value)

        # --- State ---
        self._target_linear_x = 0.0
        self._target_angular_z = 0.0
        self._last_cmd_time = -math.inf
        self._watchdog_tripped = False
        self._last_i2c_warn_time = -math.inf

        self._prev_enc_counts = None
        self._prev_enc_time = None
        self._initial_enc_counts = None
        self._last_sent_channels = None
        self._last_write_time = -math.inf

        # --- Initialize Hiwonder I2C Driver ---
        self.driver = HiwonderI2CInterface(
            bus_id=self.i2c_bus,
            address=self.i2c_address,
            motor_type=self.motor_type,
            encoder_polarity=self.encoder_polarity,
            control_mode=self.control_mode,
            dry_run=self.dry_run,
        )

        # --- ROS 2 Pub/Sub ---
        # RELIABLE QoS on /joint_states matches both BEST_EFFORT (qos_profile_sensor_data
        # in mission_controller.py) and RELIABLE subscribers (robot_state_publisher, ros2 topic echo).
        self.joint_pub = self.create_publisher(JointState, self.joint_states_topic, 10)
        self.cmd_sub = self.create_subscription(
            Twist,
            self.cmd_vel_topic,
            self._cmd_vel_callback,
            10,
        )

        period = 1.0 / max(1.0, self.control_rate_hz)
        self.timer = self.create_timer(period, self._control_loop)

        self.get_logger().info(
            f'Hiwonder motor driver started | I2C bus={self.i2c_bus} addr=0x{self.i2c_address:02X} | '
            f'mode={self.control_mode} | sub={self.cmd_vel_topic} | pub={self.joint_states_topic} | '
            f'dry_run={self.dry_run}'
        )

    def _cmd_vel_callback(self, msg: Twist) -> None:
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        if not (math.isfinite(v) and math.isfinite(w)):
            self.get_logger().warn('Received non-finite /cmd_vel; stopping motors for safety.')
            self._target_linear_x = 0.0
            self._target_angular_z = 0.0
            self._last_cmd_time = -math.inf
            return

        self._target_linear_x = v
        self._target_angular_z = w
        self._last_cmd_time = time.monotonic()
        self._watchdog_tripped = False

    def _wheel_rad_s_to_hiwonder_cmd(self, wheel_rad_s: float) -> int:
        """Convert desired wheel angular speed (rad/s) to a Hiwonder int8 channel command."""
        if abs(wheel_rad_s) < 1e-4:
            return 0

        if self.control_mode == 'speed':
            # Hiwonder closed-loop speed register (0x33) expects encoder ticks per 10 ms (0.01 s).
            ticks_per_sec = wheel_rad_s * (self.encoder_ticks_per_rev / (2.0 * math.pi))
            ticks_per_10ms = ticks_per_sec * 0.01
            return int(round(clamp(ticks_per_10ms, -100.0, 100.0)))

        # Open-loop PWM mode (0x1F): linear mapping from rad/s to [-max_pwm, max_pwm]
        max_rad_s = self.max_wheel_rpm * (2.0 * math.pi / 60.0)
        ratio = clamp(wheel_rad_s / max_rad_s, -1.0, 1.0)
        pwm = ratio * self.max_pwm
        if self.min_pwm_deadband > 0:
            sign = 1.0 if pwm > 0 else -1.0
            pwm = sign * max(abs(pwm), float(self.min_pwm_deadband))
        return int(round(clamp(pwm, -100.0, 100.0)))

    def _send_wheel_commands(self, linear_x: float, angular_z: float) -> None:
        w_left, w_right = diff_drive_wheel_rad_s(
            linear_x,
            angular_z,
            self.wheel_radius_m,
            self.track_width_m,
            self.max_wheel_rpm,
        )

        left_cmd = self._wheel_rad_s_to_hiwonder_cmd(w_left * self.left_motor_sign)
        right_cmd = self._wheel_rad_s_to_hiwonder_cmd(w_right * self.right_motor_sign)

        channels = [0, 0, 0, 0]
        channels[self.left_channel] = left_cmd
        channels[self.right_channel] = right_cmd

        if self.control_mode == 'speed':
            # 0x33 holds speed smoothly on the Hiwonder STM32; only write when the
            # command changes or as a 5 Hz keep-alive to keep shared I2C bus 1 light.
            now = time.monotonic()
            if channels != self._last_sent_channels or (now - self._last_write_time) >= 0.2:
                self.driver.set_fixed_speed(channels)
                self._last_sent_channels = list(channels)
                self._last_write_time = now
        else:
            self.driver.set_fixed_pwm(channels)
            self._last_sent_channels = list(channels)
            self._last_write_time = time.monotonic()

    def _publish_encoders(self) -> None:
        counts = self.driver.read_encoders()
        now_mono = time.monotonic()
        now_ros = self.get_clock().now().to_msg()

        left_raw = counts[self.left_channel] * self.left_encoder_sign
        right_raw = counts[self.right_channel] * self.right_encoder_sign

        if self._initial_enc_counts is None:
            self._initial_enc_counts = (left_raw, right_raw)
            self._prev_enc_counts = (left_raw, right_raw)
            self._prev_enc_time = now_mono
            return

        dt = now_mono - self._prev_enc_time
        if dt <= 1e-4:
            return

        rad_per_tick = (2.0 * math.pi) / self.encoder_ticks_per_rev
        pos_left = (left_raw - self._initial_enc_counts[0]) * rad_per_tick
        pos_right = (right_raw - self._initial_enc_counts[1]) * rad_per_tick

        vel_left = (left_raw - self._prev_enc_counts[0]) * rad_per_tick / dt
        vel_right = (right_raw - self._prev_enc_counts[1]) * rad_per_tick / dt

        self._prev_enc_counts = (left_raw, right_raw)
        self._prev_enc_time = now_mono

        msg = JointState()
        msg.header.stamp = now_ros
        msg.name = ['left_wheel_joint', 'right_wheel_joint']
        msg.position = [float(pos_left), float(pos_right)]
        msg.velocity = [float(vel_left), float(vel_right)]
        self.joint_pub.publish(msg)

    def _control_loop(self) -> None:
        now = time.monotonic()
        timed_out = (now - self._last_cmd_time) > self.cmd_timeout_sec

        if timed_out:
            if not self._watchdog_tripped and math.isfinite(self._last_cmd_time):
                self.get_logger().warn(
                    f'No command on {self.cmd_vel_topic} for >{self.cmd_timeout_sec:.2f} s; stopping motors.'
                )
                self._watchdog_tripped = True
            v_cmd, w_cmd = 0.0, 0.0
        else:
            v_cmd, w_cmd = self._target_linear_x, self._target_angular_z

        try:
            self._send_wheel_commands(v_cmd, w_cmd)
            self._publish_encoders()
        except OSError as exc:
            if now - self._last_i2c_warn_time > 1.0:
                self.get_logger().error(f'I2C communication error on 0x{self.i2c_address:02X}: {exc}')
                self._last_i2c_warn_time = now

    def stop_motors(self) -> None:
        try:
            self.driver.stop_all()
        except OSError as exc:
            self.get_logger().error(f'Failed to stop motors cleanly over I2C: {exc}')

    def destroy_node(self) -> None:
        self.stop_motors()
        self.driver.close()
        super().destroy_node()


def main() -> None:
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = HiwonderMotorDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Always stop motors and release I2C even if ROS context already shut down
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
