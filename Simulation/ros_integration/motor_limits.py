"""Differential-drive wheel limits in SI units, using measured CAD geometry."""
import math

WHEEL_RADIUS_M = .034
TRACK_WIDTH_M = .20849
MOTOR_NOMINAL_RPM = 250.


def wheel_rpm(v, yaw_rate):
    factor = 60. / (2*math.pi*WHEEL_RADIUS_M)
    return ((v - .5*TRACK_WIDTH_M*yaw_rate)*factor,
            (v + .5*TRACK_WIDTH_M*yaw_rate)*factor)


def clamp_twist(v, yaw_rate, rpm_limit):
    """Preserve curvature while limiting both wheel shaft speeds."""
    if rpm_limit <= 0.:
        return v, yaw_rate
    peak = max(map(abs, wheel_rpm(v, yaw_rate)))
    scale = min(1., rpm_limit/peak) if peak else 1.
    return v*scale, yaw_rate*scale


def linear_limit(yaw_rate, rpm_limit):
    """How much forward speed remains available at a prescribed yaw rate."""
    if rpm_limit <= 0.:
        return math.inf
    return max(0., 2*math.pi*WHEEL_RADIUS_M*rpm_limit/60.-.5*TRACK_WIDTH_M*abs(yaw_rate))
