#!/usr/bin/env python3
"""Unified low-level ROS 2 hardware bridge for the Raspberry Pi AMR.

Combines your verified Hiwonder 0x34 speed-mode driver (130 mm wheels) with
your calibrated MPU6050 (0x68) and Adafruit-vendor VL53L0X (0x29) drivers on
a single shared I2C Bus 1 handle (zero bus collisions):
  1. Hiwonder 4-ch Motor Driver (0x34):
       - Subscribes: /cmd_vel        (geometry_msgs/Twist)
       - Publishes:  /joint_states   (sensor_msgs/JointState)
  2. MPU6050 IMU (0x68):
       - Publishes:  /imu/data       (sensor_msgs/Imu, SI units: rad/s & m/s^2)
  3. VL53L0X ToF Distance Sensor (0x29):
       - Publishes:  /tof/range      (sensor_msgs/Range, meters; +inf = clear)
       - Automatically uses your existing vendor/adafruit_vl53l0x driver if present.
"""

from contextlib import contextmanager
import ctypes
import math
import os
import struct
import sys
import threading
import time
import types

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState, Range

try:
    import fcntl
except ImportError:  # Windows fallback for offline checks
    fcntl = None

try:
    from smbus2 import SMBus, i2c_msg
except ImportError:
    SMBus = None
    i2c_msg = None


# =============================================================================
# ROS 2 TOPIC NAMES (edit here if your project uses different topic names)
# =============================================================================
CMD_VEL_TOPIC = '/cmd_vel'            # <-- PUT YOUR PROJECT'S VELOCITY COMMAND TOPIC NAME HERE
JOINT_STATES_TOPIC = '/joint_states'  # <-- Wheel encoder feedback topic for mission_controller.py
IMU_TOPIC = '/imu/data'               # <-- IMU topic for mission_controller.py
TOF_TOPIC = '/tof/range'              # <-- ToF obstacle distance topic for mission_controller.py

# =============================================================================
# I2C BUS & DEVICE ADDRESSES (Raspberry Pi I2C Bus 1)
# =============================================================================
I2C_BUS_ID = 1
I2C_LOCK_PATH = '/tmp/amr_i2c_bus1.lock'

HIWONDER_ADDR = 0x34
MPU6050_ADDR = 0x68
VL53L0X_ADDR = 0x29
NO_TARGET_MM = 8000

# =============================================================================
# VEHICLE GEOMETRY (physical robot with 130 mm wheels)
# =============================================================================
DEFAULT_WHEEL_RADIUS_M = 0.065        # 130 mm diameter -> 0.065 m radius
DEFAULT_TRACK_WIDTH_M = 0.20849       # Center-to-center rear wheel separation (m)
DEFAULT_MOTOR_RPM_LIMIT = 250.0       # Full nominal motor max RPM (~1.70 m/s with 130 mm wheels)

# =============================================================================
# HIWONDER 0x34 REGISTER MAP
# =============================================================================
HW_REG_MOTOR_TYPE = 0x14
HW_REG_ENCODER_POLARITY = 0x15
HW_REG_FIXED_PWM = 0x1F
HW_REG_FIXED_SPEED = 0x33
HW_REG_ENCODER_TOTAL = 0x3C
HW_MOTOR_TYPE_JGB37_520 = 3

# =============================================================================
# MPU6050 0x68 REGISTER MAP (matches pi_sensors.py: +-500 deg/s, +-4 g, 100 Hz)
# =============================================================================
MPU_REG_SMPLRT_DIV = 0x19
MPU_REG_CONFIG = 0x1A
MPU_REG_GYRO_CONFIG = 0x1B
MPU_REG_ACCEL_CONFIG = 0x1C
MPU_REG_ACCEL_XOUT_H = 0x3B
MPU_REG_PWR_MGMT_1 = 0x6B
MPU_REG_WHO_AM_I = 0x75

MPU_GYRO_LSB_PER_DPS = 65.5           # +-500 deg/s
MPU_ACCEL_LSB_PER_G = 8192.0          # +-4 g
GRAVITY_M_S2 = 9.80665
DEG_TO_RAD = math.pi / 180.0

# Linux kernel I2C_RDWR ioctl definitions (zero-dependency fallback when smbus2 is absent)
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


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def to_int8_byte(value: int) -> int:
    return max(-128, min(127, int(round(value)))) & 0xFF


def parse_axes(spec: str) -> list[tuple[int, float]]:
    """Parse 'x,y,z' or '-y,x,z' into (sensor_index, sign) matching pi_sensors.py."""
    parts = [p.strip().lower() for p in spec.split(',')]
    if len(parts) != 3:
        raise ValueError('imu_axes needs three comma-separated entries, e.g. "x,y,z"')
    result = []
    for part in parts:
        sign = -1.0 if part.startswith('-') else 1.0
        axis = part.lstrip('+-')
        if axis not in ('x', 'y', 'z'):
            raise ValueError(f'invalid axis "{part}" in imu_axes')
        result.append(('xyz'.index(axis), sign))
    if sorted(i for i, _ in result) != [0, 1, 2]:
        raise ValueError('imu_axes must use each sensor axis exactly once')
    return result


def remap_axes(values: tuple[float, float, float], axes: list[tuple[int, float]]) -> tuple[float, float, float]:
    return tuple(sign * values[idx] for idx, sign in axes)


def diff_drive_wheel_rad_s(
    linear_x: float,
    angular_z: float,
    wheel_radius_m: float,
    track_width_m: float,
    max_wheel_rpm: float,
) -> tuple[float, float]:
    """Convert body Twist (v [m/s], w [rad/s]) to wheel angular speeds (rad/s)."""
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


# =============================================================================
# SHARED LOW-LEVEL I2C BUS (also compatible with adafruit_bus_device / VL53L0X)
# =============================================================================
class SharedI2CBus:
    """Thread- and process-safe I2C bus wrapper compatible with Adafruit drivers."""

    def __init__(self, bus_id: int = I2C_BUS_ID, lock_path: str = I2C_LOCK_PATH, dry_run: bool = False):
        self.bus_id = bus_id
        self.dry_run = dry_run
        self._thread_lock = threading.Lock()
        self._lock_file = None
        self._bus = None
        self._fd = None

        if not self.dry_run:
            if fcntl is not None and lock_path:
                self._lock_file = open(lock_path, 'a+')
            if SMBus is not None and i2c_msg is not None:
                self._bus = SMBus(self.bus_id)
            elif fcntl is not None:
                self._fd = os.open(f'/dev/i2c-{self.bus_id}', os.O_RDWR)
            else:
                raise RuntimeError('Linux I2C (/dev/i2c-*) is not available on this OS.')

    @contextmanager
    def _guard(self):
        with self._thread_lock:
            if self._lock_file is not None and fcntl is not None:
                fcntl.flock(self._lock_file.fileno(), fcntl.LOCK_EX)
            try:
                yield
            finally:
                if self._lock_file is not None and fcntl is not None:
                    fcntl.flock(self._lock_file.fileno(), fcntl.LOCK_UN)

    def raw_write(self, address: int, data: bytes | list[int]) -> None:
        if self.dry_run:
            return
        raw = [b & 0xFF for b in data]
        with self._guard():
            if self._bus is not None:
                self._bus.i2c_rdwr(i2c_msg.write(address, raw))
            else:
                buf = (ctypes.c_uint8 * max(1, len(raw)))(*raw)
                msg = _LinuxI2CMsg(addr=address, flags=0, len=len(raw), buf=buf)
                ioctl_data = _LinuxI2CRdwrData(msgs=ctypes.pointer(msg), nmsgs=1)
                fcntl.ioctl(self._fd, _I2C_RDWR, ioctl_data)

    def raw_read(self, address: int, count: int) -> bytes:
        if self.dry_run:
            return bytes(count)
        with self._guard():
            if self._bus is not None:
                r = i2c_msg.read(address, count)
                self._bus.i2c_rdwr(r)
                return bytes(r)
            rx_buf = (ctypes.c_uint8 * max(1, count))()
            msg = _LinuxI2CMsg(addr=address, flags=_I2C_M_RD, len=count, buf=rx_buf)
            ioctl_data = _LinuxI2CRdwrData(msgs=ctypes.pointer(msg), nmsgs=1)
            fcntl.ioctl(self._fd, _I2C_RDWR, ioctl_data)
            return bytes(rx_buf[:count])

    def write_then_read(self, address: int, out_data: bytes | list[int], count: int) -> bytes:
        if self.dry_run:
            return bytes(count)
        raw = [b & 0xFF for b in out_data]
        with self._guard():
            if self._bus is not None:
                w = i2c_msg.write(address, raw)
                r = i2c_msg.read(address, count)
                self._bus.i2c_rdwr(w, r)
                return bytes(r)
            tx_buf = (ctypes.c_uint8 * max(1, len(raw)))(*raw)
            rx_buf = (ctypes.c_uint8 * max(1, count))()
            msgs = (_LinuxI2CMsg * 2)(
                _LinuxI2CMsg(addr=address, flags=0, len=len(raw), buf=tx_buf),
                _LinuxI2CMsg(addr=address, flags=_I2C_M_RD, len=count, buf=rx_buf),
            )
            ioctl_data = _LinuxI2CRdwrData(msgs=msgs, nmsgs=2)
            fcntl.ioctl(self._fd, _I2C_RDWR, ioctl_data)
            return bytes(rx_buf[:count])

    def write_bytes(self, address: int, register: int, payload: list[int]) -> None:
        self.raw_write(address, [register & 0xFF] + [b & 0xFF for b in payload])

    def write_u8(self, address: int, register: int, value: int) -> None:
        self.write_bytes(address, register, [value & 0xFF])

    def read_bytes(self, address: int, register: int, count: int) -> bytes:
        return self.write_then_read(address, [register & 0xFF], count)

    def read_u8(self, address: int, register: int) -> int:
        return self.read_bytes(address, register, 1)[0]

    # --- busio.I2C subset expected by adafruit_bus_device / adafruit_vl53l0x ---
    def try_lock(self) -> bool:
        return True

    def unlock(self) -> None:
        pass

    def writeto(self, address, buffer, *, start=0, end=None):
        data = bytes(buffer[start:end])
        if not data:
            self.raw_read(address, 1)
            return
        self.raw_write(address, data)

    def readfrom_into(self, address, buffer, *, start=0, end=None):
        end = len(buffer) if end is None else end
        buffer[start:end] = self.raw_read(address, end - start)

    def writeto_then_readfrom(
        self, address, out_buffer, in_buffer, *, out_start=0, out_end=None, in_start=0, in_end=None
    ):
        in_end = len(in_buffer) if in_end is None else in_end
        in_buffer[in_start:in_end] = self.write_then_read(
            address, bytes(out_buffer[out_start:out_end]), in_end - in_start
        )

    def close(self) -> None:
        if self._bus is not None:
            self._bus.close()
            self._bus = None
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None
        if self._lock_file is not None:
            self._lock_file.close()
            self._lock_file = None


# =============================================================================
# 1. HIWONDER 0x34 MOTOR + ENCODER DRIVER
# =============================================================================
class HiwonderDriver:
    def __init__(
        self,
        bus: SharedI2CBus,
        address: int = HIWONDER_ADDR,
        motor_type: int = HW_MOTOR_TYPE_JGB37_520,
        encoder_polarity: int = 0,
        control_mode: str = 'speed',
    ):
        self.bus = bus
        self.address = address
        self.motor_type = motor_type
        self.encoder_polarity = encoder_polarity
        self.control_mode = control_mode
        self.configure()

    def configure(self) -> None:
        self.bus.write_u8(self.address, HW_REG_MOTOR_TYPE, self.motor_type)
        time.sleep(0.01)
        self.bus.write_u8(self.address, HW_REG_ENCODER_POLARITY, self.encoder_polarity)
        time.sleep(0.01)
        self.stop_all()

    def set_fixed_speed(self, speeds_4ch: list[int]) -> None:
        payload = [to_int8_byte(clamp(s, -100, 100)) for s in speeds_4ch]
        self.bus.write_bytes(self.address, HW_REG_FIXED_SPEED, payload)

    def set_fixed_pwm(self, pwms_4ch: list[int]) -> None:
        payload = [to_int8_byte(clamp(p, -100, 100)) for p in pwms_4ch]
        self.bus.write_bytes(self.address, HW_REG_FIXED_PWM, payload)

    def read_encoders(self) -> tuple[int, int, int, int]:
        raw = self.bus.read_bytes(self.address, HW_REG_ENCODER_TOTAL, 16)
        return struct.unpack('<4i', raw)

    def stop_all(self) -> None:
        if self.control_mode == 'speed':
            self.set_fixed_speed([0, 0, 0, 0])
        else:
            self.set_fixed_pwm([0, 0, 0, 0])


# =============================================================================
# 2. MPU6050 0x68 IMU DRIVER (matches pi_sensors.py settings: +-500 dps, +-4 g)
# =============================================================================
class MPU6050Driver:
    def __init__(self, bus: SharedI2CBus, address: int = MPU6050_ADDR):
        self.bus = bus
        self.address = address
        self.who_am_i = 0
        self.configure()

    def configure(self) -> None:
        self.who_am_i = self.bus.read_u8(self.address, MPU_REG_WHO_AM_I)
        if not self.bus.dry_run and self.who_am_i in (0x00, 0xFF):
            raise OSError(f'No IMU answering at 0x{self.address:02X}')
        for reg, val in (
            (MPU_REG_PWR_MGMT_1, 0x01),   # wake up, PLL on gyro X
            (MPU_REG_SMPLRT_DIV, 9),      # 1 kHz / 10 = 100 Hz
            (MPU_REG_CONFIG, 3),          # DLPF ~42 Hz
            (MPU_REG_GYRO_CONFIG, 1 << 3),   # +-500 deg/s
            (MPU_REG_ACCEL_CONFIG, 1 << 3),  # +-4 g
        ):
            self.bus.write_u8(self.address, reg, val)
        time.sleep(0.05)

    def read_si(self) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
        """Return ((ax, ay, az) [m/s^2], (gx, gy, gz) [rad/s]) in sensor axes."""
        raw = self.bus.read_bytes(self.address, MPU_REG_ACCEL_XOUT_H, 14)
        ax, ay, az, _temp, gx, gy, gz = struct.unpack('>7h', raw)
        # If MPU6050 experienced a power dip it resets to SLEEP mode and returns all zeros.
        if not self.bus.dry_run and (ax == 0 and ay == 0 and az == 0 and gx == 0 and gy == 0 and gz == 0):
            raise OSError('MPU6050 returned all zeros (reset to sleep mode; re-initializing)')
        accel = (
            (ax / MPU_ACCEL_LSB_PER_G) * GRAVITY_M_S2,
            (ay / MPU_ACCEL_LSB_PER_G) * GRAVITY_M_S2,
            (az / MPU_ACCEL_LSB_PER_G) * GRAVITY_M_S2,
        )
        gyro = (
            (gx / MPU_GYRO_LSB_PER_DPS) * DEG_TO_RAD,
            (gy / MPU_GYRO_LSB_PER_DPS) * DEG_TO_RAD,
            (gz / MPU_GYRO_LSB_PER_DPS) * DEG_TO_RAD,
        )
        return accel, gyro


# =============================================================================
# 3. VL53L0X 0x29 TOF DRIVER (uses your existing Adafruit vendor driver!)
# =============================================================================
def _find_vendor_dirs(explicit_dir: str) -> list[str]:
    home = os.path.expanduser('~')
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        explicit_dir,
        os.path.join(here, 'vendor'),
        os.path.join(here, 'ros_hardware', 'vendor'),
        os.path.join(home, 'vendor'),
        os.path.join(home, 'ros_hardware', 'vendor'),
        os.path.join(home, 'Hardware', 'ros_hardware', 'vendor'),
        os.path.join(home, 'Autonomous-Systems-Project', 'Hardware', 'ros_hardware', 'vendor'),
    ]
    return [d for d in candidates if d and os.path.isdir(d)]


def load_adafruit_vl53l0x(vendor_dir: str = ''):
    """Import adafruit_vl53l0x without Blinka (same stub logic as pi_sensors.py)."""
    for d in _find_vendor_dirs(vendor_dir):
        if d not in sys.path:
            sys.path.insert(0, d)
    if 'micropython' not in sys.modules:
        stub = types.ModuleType('micropython')
        stub.const = lambda value: value
        sys.modules['micropython'] = stub
    for name, attrs in (
        ('busio', ('I2C',)),
        ('circuitpython_typing', ('ReadableBuffer', 'WriteableBuffer')),
    ):
        try:
            __import__(name)
        except ImportError:
            stub = types.ModuleType(name)
            for attr in attrs:
                setattr(stub, attr, object)
            sys.modules[name] = stub
    import adafruit_vl53l0x
    return adafruit_vl53l0x


class AdafruitToFDriver:
    """Wrapper around your tested vendor/adafruit_vl53l0x in continuous mode."""

    def __init__(
        self,
        bus: SharedI2CBus,
        vendor_dir: str = '',
        address: int = VL53L0X_ADDR,
        timing_budget_us: int = 33000,
    ):
        self.bus = bus
        self.sensor = None
        if not bus.dry_run:
            driver = load_adafruit_vl53l0x(vendor_dir)
            self.sensor = driver.VL53L0X(bus, address=address, io_timeout_s=0.5)
            self.sensor.measurement_timing_budget = timing_budget_us
            self.sensor.start_continuous()

    def poll_range_mm(self) -> int | None:
        if self.bus.dry_run:
            return NO_TARGET_MM
        if not self.sensor.data_ready:
            return None
        mm = self.sensor.read_range()
        return NO_TARGET_MM if mm >= NO_TARGET_MM else mm

    def stop(self) -> None:
        if self.sensor is not None:
            try:
                self.sensor.stop_continuous()
            except Exception:
                pass


# =============================================================================
# UNIFIED ROS 2 HARDWARE BRIDGE NODE
# =============================================================================
class AMRHardwareBridgeNode(Node):
    def __init__(self):
        super().__init__('amr_hardware_bridge')

        # --- Topics ---
        self.cmd_vel_topic = str(
            self.declare_parameter('cmd_vel_topic', CMD_VEL_TOPIC).value  # <-- PUT YOUR TOPIC NAME IN CMD_VEL_TOPIC ABOVE OR OVERRIDE VIA PARAM
        )
        self.joint_states_topic = str(self.declare_parameter('joint_states_topic', JOINT_STATES_TOPIC).value)
        self.imu_topic = str(self.declare_parameter('imu_topic', IMU_TOPIC).value)
        self.tof_topic = str(self.declare_parameter('tof_topic', TOF_TOPIC).value)

        # --- Bus & Device Enable Flags ---
        self.i2c_bus_id = int(self.declare_parameter('i2c_bus', I2C_BUS_ID).value)
        self.dry_run = bool(self.declare_parameter('dry_run', False).value)
        self.enable_motors = bool(self.declare_parameter('enable_motors', True).value)
        self.enable_imu = bool(self.declare_parameter('enable_imu', True).value)
        self.enable_tof = bool(self.declare_parameter('enable_tof', True).value)
        self.vendor_dir = str(self.declare_parameter('vendor_dir', '').value)
        # Set print_tof_only:=true to print ONLY clean ToF distance in this terminal
        self.print_tof_only = bool(self.declare_parameter('print_tof_only', False).value)

        # --- Hiwonder 0x34 Parameters (verified smooth on your robot with 130 mm wheels) ---
        self.control_mode = str(self.declare_parameter('control_mode', 'speed').value).lower()
        if self.control_mode not in ('speed', 'pwm'):
            raise ValueError("control_mode must be 'speed' or 'pwm'")
        self.left_channel = int(self.declare_parameter('left_motor_channel', 0).value)
        self.right_channel = int(self.declare_parameter('right_motor_channel', 1).value)
        if not (0 <= self.left_channel <= 3 and 0 <= self.right_channel <= 3) or self.left_channel == self.right_channel:
            raise ValueError('left_motor_channel and right_motor_channel must be distinct integers in [0, 3]')
        self.left_motor_sign = int(self.declare_parameter('left_motor_sign', -1).value)
        self.right_motor_sign = int(self.declare_parameter('right_motor_sign', -1).value)
        self.left_encoder_sign = int(self.declare_parameter('left_encoder_sign', -1).value)
        self.right_encoder_sign = int(self.declare_parameter('right_encoder_sign', -1).value)
        self.wheel_radius_m = float(self.declare_parameter('wheel_radius_m', DEFAULT_WHEEL_RADIUS_M).value)
        self.track_width_m = float(self.declare_parameter('track_width_m', DEFAULT_TRACK_WIDTH_M).value)
        self.max_wheel_rpm = float(self.declare_parameter('max_wheel_rpm', DEFAULT_MOTOR_RPM_LIMIT).value)
        self.encoder_ticks_per_rev = float(self.declare_parameter('encoder_ticks_per_rev', 1496.0).value)
        self.max_pwm = int(self.declare_parameter('max_pwm', 100).value)

        # --- MPU6050 0x68 Parameters (compatible with tools/imu_calibrate.py) ---
        self.imu_axes = parse_axes(str(self.declare_parameter('imu_axes', 'x,y,z').value))
        self.auto_calibrate_imu = bool(self.declare_parameter('auto_calibrate_imu', True).value)
        self.imu_calib_samples = int(self.declare_parameter('imu_calib_samples', 50).value)
        self.gyro_bias = [
            float(self.declare_parameter('gyro_bias_x', 0.0).value),
            float(self.declare_parameter('gyro_bias_y', 0.0).value),
            float(self.declare_parameter('gyro_bias_z', 0.0).value),
        ]
        self.accel_offset = [float(v) for v in self.declare_parameter('accel_offset', [0.2347, 0.2716, 3.6971]).value]
        self.accel_scale = [float(v) for v in self.declare_parameter('accel_scale', [1.0000, 1.0000, 0.9983]).value]

        # --- VL53L0X 0x29 Parameters (compatible with tools/tof_calibrate.py & hardware_params.yaml) ---
        self.tof_min_range = float(self.declare_parameter('tof_min_range', 0.03).value)
        self.tof_max_range = float(self.declare_parameter('tof_max_range', 1.30).value)
        self.tof_timing_budget_us = int(self.declare_parameter('tof_timing_budget_us', 33000).value)
        self.tof_scale = float(self.declare_parameter('tof_scale', 1.0).value)
        # Constant ToF offset in meters (negative subtracts over-reading; e.g. -0.05 = -5 cm)
        self.tof_offset_m = float(self.declare_parameter('tof_offset_m', -0.05).value)
        # mission_controller expects ToF at 0.325 m ahead of rear axle; shifts readings if mounted elsewhere
        self.tof_x_shift_m = float(self.declare_parameter('tof_x_m', 0.325).value) - 0.325

        # --- Loop Rate & Safety Watchdog ---
        # 40 Hz with ToF polled every 2nd tick (~20 Hz) keeps Pi 4B I2C bus rock-solid with Hiwonder STM32
        self.loop_rate_hz = float(self.declare_parameter('loop_rate_hz', 40.0).value)
        self.cmd_timeout_sec = float(self.declare_parameter('cmd_timeout_sec', 0.5).value)

        # --- Internal State ---
        self._tick_count = 0
        self._target_linear_x = 0.0
        self._target_angular_z = 0.0
        self._last_cmd_time = -math.inf
        self._watchdog_tripped = False
        self._last_sent_channels = None
        self._last_motor_write_time = -math.inf
        self._prev_enc_counts = None
        self._prev_enc_time = None
        self._initial_enc_counts = None
        self._last_vel_l = 0.0
        self._last_vel_r = 0.0
        self._last_warn = {}
        self._next_retry_time = 0.0

        # --- Initialize Shared I2C Bus & Devices (resilient retry, no crash on transient I2C glitch) ---
        self.bus = SharedI2CBus(bus_id=self.i2c_bus_id, dry_run=self.dry_run)
        self.motors = None
        self.imu = None
        self.tof = None
        self._connect_devices()

        # --- ROS 2 Pub/Sub ---
        self.joint_pub = self.create_publisher(JointState, self.joint_states_topic, 10)
        self.imu_pub = self.create_publisher(Imu, self.imu_topic, 10)
        self.tof_pub = self.create_publisher(Range, self.tof_topic, 10)
        self.cmd_sub = self.create_subscription(Twist, self.cmd_vel_topic, self._cmd_vel_callback, 10)

        self.timer = self.create_timer(1.0 / max(1.0, self.loop_rate_hz), self._loop_tick)
        self.get_logger().info(
            f'AMR hardware bridge running @ {self.loop_rate_hz:.0f} Hz | '
            f'sub={self.cmd_vel_topic} | pub={self.joint_states_topic}, {self.imu_topic}, {self.tof_topic}'
        )

    def _warn_throttled(self, key: str, message: str, interval: float = 2.0) -> None:
        now = time.monotonic()
        if now - self._last_warn.get(key, -math.inf) >= interval:
            self.get_logger().error(message)
            self._last_warn[key] = now

    def _connect_devices(self) -> None:
        if self.enable_motors and self.motors is None:
            try:
                self.motors = HiwonderDriver(self.bus, control_mode=self.control_mode)
                self.get_logger().info(
                    f'Hiwonder 0x{HIWONDER_ADDR:02X} ready | mode={self.control_mode} | '
                    f'R={self.wheel_radius_m:.3f} m | L={self.track_width_m:.5f} m'
                )
            except OSError as exc:
                self._warn_throttled('motor_init', f'Hiwonder 0x34 not ready: {exc}', 5.0)

        if self.enable_imu and self.imu is None:
            try:
                self.imu = MPU6050Driver(self.bus)
                self.get_logger().info(f'MPU6050 0x{MPU6050_ADDR:02X} ready (WHO_AM_I=0x{self.imu.who_am_i:02X})')
                if self.auto_calibrate_imu and not self.dry_run:
                    self._calibrate_imu_at_rest()
            except OSError as exc:
                self._warn_throttled('imu_init', f'MPU6050 0x68 not ready: {exc}', 5.0)

        if self.enable_tof and self.tof is None:
            try:
                self.tof = AdafruitToFDriver(
                    self.bus,
                    vendor_dir=self.vendor_dir,
                    address=VL53L0X_ADDR,
                    timing_budget_us=self.tof_timing_budget_us,
                )
                self.get_logger().info(f'VL53L0X 0x{VL53L0X_ADDR:02X} ready (Adafruit continuous mode)')
            except ImportError:
                self._warn_throttled(
                    'tof_import',
                    'adafruit_vl53l0x not found! Pass -p vendor_dir:=/path/to/vendor (from AMR_sensor_calibration).',
                    10.0,
                )
            except (OSError, RuntimeError, ValueError) as exc:
                self._warn_throttled('tof_init', f'VL53L0X 0x29 not ready: {exc}', 5.0)

    def _calibrate_imu_at_rest(self) -> None:
        self.get_logger().info('Calibrating MPU6050 gyro at rest — keep robot still (~1.2 s)...')
        # Let gyro PLL & DLPF fully settle after wake-up before sampling
        time.sleep(0.30)
        count = max(20, self.imu_calib_samples)
        for attempt in range(5):
            samples_x, samples_y, samples_z = [], [], []
            for _ in range(count):
                try:
                    _accel, gyro = self.imu.read_si()
                    samples_x.append(gyro[0])
                    samples_y.append(gyro[1])
                    samples_z.append(gyro[2])
                except OSError:
                    pass
                time.sleep(0.015)
            if len(samples_z) >= 15:
                spread_z = max(samples_z) - min(samples_z)
                if spread_z <= 0.08 or attempt == 4:
                    self.gyro_bias = [
                        sum(samples_x) / len(samples_x),
                        sum(samples_y) / len(samples_y),
                        sum(samples_z) / len(samples_z),
                    ]
                    self.get_logger().info(
                        f'MPU6050 gyro bias ({len(samples_z)} samples, spread_z={math.degrees(spread_z):.2f} deg/s): '
                        f'bx={self.gyro_bias[0]:+.5f}, by={self.gyro_bias[1]:+.5f}, bz={self.gyro_bias[2]:+.5f} rad/s'
                    )
                    return
                self.get_logger().warn(
                    f'Robot moved during IMU calibration (spread={math.degrees(spread_z):.1f} deg/s); retrying...'
                )

    def _cmd_vel_callback(self, msg: Twist) -> None:
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        if not (math.isfinite(v) and math.isfinite(w)):
            self._target_linear_x = 0.0
            self._target_angular_z = 0.0
            self._last_cmd_time = -math.inf
            return
        self._target_linear_x = v
        self._target_angular_z = w
        self._last_cmd_time = time.monotonic()
        self._watchdog_tripped = False

    def _wheel_rad_s_to_cmd(self, wheel_rad_s: float) -> int:
        if abs(wheel_rad_s) < 1e-4:
            return 0
        if self.control_mode == 'speed':
            ticks_per_10ms = wheel_rad_s * (self.encoder_ticks_per_rev / (2.0 * math.pi)) * 0.01
            return int(round(clamp(ticks_per_10ms, -100.0, 100.0)))
        max_rad_s = self.max_wheel_rpm * (2.0 * math.pi / 60.0)
        return int(round(clamp((wheel_rad_s / max_rad_s) * self.max_pwm, -100.0, 100.0)))

    def _update_motors_and_encoders(self, now_mono: float) -> None:
        if self.motors is None:
            return
        timed_out = (now_mono - self._last_cmd_time) > self.cmd_timeout_sec
        if timed_out:
            if not self._watchdog_tripped and math.isfinite(self._last_cmd_time):
                self.get_logger().warn(f'No {self.cmd_vel_topic} for >{self.cmd_timeout_sec:.2f} s; stopping motors.')
                self._watchdog_tripped = True
            v_cmd, w_cmd = 0.0, 0.0
        else:
            v_cmd, w_cmd = self._target_linear_x, self._target_angular_z

        w_left, w_right = diff_drive_wheel_rad_s(
            v_cmd, w_cmd, self.wheel_radius_m, self.track_width_m, self.max_wheel_rpm
        )
        channels = [0, 0, 0, 0]
        channels[self.left_channel] = self._wheel_rad_s_to_cmd(w_left * self.left_motor_sign)
        channels[self.right_channel] = self._wheel_rad_s_to_cmd(w_right * self.right_motor_sign)

        # Automatic breakaway stiction sync: if both wheels are commanded together from rest and one
        # gearbox starts spinning first while the other lags in stiction, give the lagging wheel a
        # brief +4 ticks/10ms breakaway boost until its encoder starts turning!
        if self.control_mode == 'speed' and abs(v_cmd) > 0.05 and abs(w_cmd) < 0.8:
            c_l = channels[self.left_channel]
            c_r = channels[self.right_channel]
            if c_l != 0 and c_r != 0:
                if abs(self._last_vel_l) > 0.25 and abs(self._last_vel_r) < 0.15:
                    step = 4 if c_r > 0 else -4
                    channels[self.right_channel] = int(clamp(c_r + step, -100, 100))
                elif abs(self._last_vel_r) > 0.25 and abs(self._last_vel_l) < 0.15:
                    step = 4 if c_l > 0 else -4
                    channels[self.left_channel] = int(clamp(c_l + step, -100, 100))

        if self.control_mode == 'speed':
            if channels != self._last_sent_channels or (now_mono - self._last_motor_write_time) >= 0.2:
                self.motors.set_fixed_speed(channels)
                self._last_sent_channels = list(channels)
                self._last_motor_write_time = now_mono
        else:
            self.motors.set_fixed_pwm(channels)
            self._last_sent_channels = list(channels)
            self._last_motor_write_time = now_mono

        counts = self.motors.read_encoders()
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
        pos_l = (left_raw - self._initial_enc_counts[0]) * rad_per_tick
        pos_r = (right_raw - self._initial_enc_counts[1]) * rad_per_tick
        vel_l = (left_raw - self._prev_enc_counts[0]) * rad_per_tick / dt
        vel_r = (right_raw - self._prev_enc_counts[1]) * rad_per_tick / dt
        self._last_vel_l = vel_l
        self._last_vel_r = vel_r

        self._prev_enc_counts = (left_raw, right_raw)
        self._prev_enc_time = now_mono

        msg = JointState()
        msg.header.stamp = now_ros
        msg.name = ['left_wheel_joint', 'right_wheel_joint']
        msg.position = [float(pos_l), float(pos_r)]
        msg.velocity = [float(vel_l), float(vel_r)]
        self.joint_pub.publish(msg)

    def _update_imu(self) -> None:
        if self.imu is None:
            return
        accel, gyro = self.imu.read_si()
        gyro_cal = (
            gyro[0] - self.gyro_bias[0],
            gyro[1] - self.gyro_bias[1],
            gyro[2] - self.gyro_bias[2],
        )
        accel_cal = tuple(
            (a - o) / s for a, o, s in zip(accel, self.accel_offset, self.accel_scale)
        )
        g = remap_axes(gyro_cal, self.imu_axes)
        a = remap_axes(accel_cal, self.imu_axes)

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = g
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = a
        self.imu_pub.publish(msg)

    def _update_tof(self) -> None:
        if self.tof is None:
            return
        raw_mm = self.tof.poll_range_mm()
        if raw_mm is None:
            return

        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tof_link'
        msg.radiation_type = Range.INFRARED
        msg.field_of_view = math.radians(25.0)
        msg.min_range = float(self.tof_min_range)
        msg.max_range = float(self.tof_max_range)

        if raw_mm >= NO_TARGET_MM:
            msg.range = math.inf
        else:
            corrected_mm = self.tof_scale * raw_mm + self.tof_offset_m * 1000.0
            dist_m = corrected_mm / 1000.0 + self.tof_x_shift_m
            if dist_m < self.tof_min_range:
                msg.range = -math.inf
            elif dist_m > self.tof_max_range:
                msg.range = math.inf
            else:
                msg.range = float(dist_m)

        self.tof_pub.publish(msg)
        if self.print_tof_only:
            if math.isinf(msg.range) and msg.range > 0:
                print('ToF: clear (> max_range)', flush=True)
            elif math.isinf(msg.range):
                print(f'ToF: < {self.tof_min_range:.2f} m', flush=True)
            else:
                print(f'ToF: {msg.range:.3f} m ({msg.range * 100:.1f} cm)', flush=True)

    def _loop_tick(self) -> None:
        now_mono = time.monotonic()
        self._tick_count += 1
        if (
            (self.enable_motors and self.motors is None)
            or (self.enable_imu and self.imu is None)
            or (self.enable_tof and self.tof is None)
        ) and now_mono >= self._next_retry_time:
            self._next_retry_time = now_mono + 2.0
            self._connect_devices()

        try:
            self._update_motors_and_encoders(now_mono)
        except OSError as exc:
            self._warn_throttled('motor', f'Hiwonder (0x34) I2C error: {exc}')

        # Brief 0.5 ms inter-device pause prevents STM32 clock-stretching overlap on Pi 4B
        time.sleep(0.0005)

        try:
            self._update_imu()
        except OSError as exc:
            self._warn_throttled('imu', f'MPU6050 (0x68) I2C error: {exc}')
            if 'all zeros' in str(exc):
                self.imu = None  # Triggers automatic wake & re-init on next retry tick

        # VL53L0X updates every ~33 ms (~30 Hz); polling every 2nd tick (~20 Hz) cuts I2C traffic
        if self._tick_count % 2 == 0:
            time.sleep(0.0005)
            try:
                self._update_tof()
            except (OSError, RuntimeError) as exc:
                self._warn_throttled('tof', f'VL53L0X (0x29) I2C error: {exc}')

    def destroy_node(self) -> None:
        if self.motors is not None:
            try:
                self.motors.stop_all()
            except OSError:
                pass
        if self.tof is not None:
            self.tof.stop()
        self.bus.close()
        super().destroy_node()


def main() -> None:
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = AMRHardwareBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
