"""Shared speed scheduling for both competition tasks, in SI units."""
from dataclasses import dataclass
import math


def clamp(value, low, high):
    return max(low, min(high, value))


@dataclass(frozen=True)
class SpeedSettings:
    correction_speed: float = .10
    lane_change_speed: float = .14
    recenter_speed: float = .14
    finish_speed: float = .12
    obstacle_approach_speed: float = .12
    close_obstacle_speed: float = .06
    obstacle_slow_distance: float = 1.20
    close_obstacle_distance: float = .45
    emergency_stop_distance: float = .20
    finish_slow_distance: float = 1.20
    finish_control_distance: float = .955
    finish_deceleration: float = .30
    acceleration: float = .35
    deceleration: float = .65
    lane_error_slow: float = .03
    lane_error_full_slow: float = .22
    heading_slow: float = .025
    heading_full_slow: float = .185
    turn_rate_slow: float = .08
    turn_rate_full_slow: float = .43

    def validate(self, switch_distance):
        for name, value in vars(self).items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
        for name in ('correction_speed', 'lane_change_speed', 'finish_speed'):
            if getattr(self, name) > 1.0:
                raise ValueError(f'{name} must be <= 1.00 m/s')
        for name in ('obstacle_approach_speed', 'close_obstacle_speed', 'recenter_speed'):
            if getattr(self, name) > .30:
                raise ValueError(f'{name} must be <= 0.30 m/s')
        if not .20 <= self.emergency_stop_distance < self.close_obstacle_distance < switch_distance:
            raise ValueError('Require 0.20 <= emergency_stop_distance < close_obstacle_distance < switch_distance')
        if not switch_distance < self.obstacle_slow_distance <= 2.0:
            raise ValueError('obstacle_slow_distance must exceed switch_distance and be <= 2.0 m')
        if self.close_obstacle_speed > self.obstacle_approach_speed:
            raise ValueError('close_obstacle_speed must not exceed obstacle_approach_speed')
        if not .85 <= self.finish_control_distance <= 3.0:
            raise ValueError('finish_control_distance must be between 0.85 and 3.0 m')
        if not .05 <= self.finish_slow_distance <= 3.0:
            raise ValueError('finish_slow_distance must be between 0.05 and 3.0 m')
        if not 0 < self.lane_error_slow < self.lane_error_full_slow < .35:
            raise ValueError('Require lane_error_slow < lane_error_full_slow < 0.35')
        if not 0 < self.heading_slow < self.heading_full_slow < .35:
            raise ValueError('Require heading_slow < heading_full_slow < 0.35 rad')
        if not 0 < self.turn_rate_slow < self.turn_rate_full_slow:
            raise ValueError('Require turn_rate_slow < turn_rate_full_slow')


def ramp_reference(previous, target, dt, acceleration, deceleration):
    # Zero targets are safety stops, not ordinary braking requests.
    if target <= 0.:
        return 0.
    return clamp(target, max(0., previous-deceleration*dt), previous+acceleration*dt)


def target_speed(cruise, mode, lane_error, heading_error, angular_command,
                 obstacle_range, remaining, switch_distance=.60, settings=None):
    cfg = settings or SpeedSettings()
    if not all(math.isfinite(v) for v in (lane_error, heading_error, angular_command, remaining)):
        return 0.
    if math.isnan(obstacle_range) or obstacle_range <= cfg.emergency_stop_distance or remaining <= .005:
        return 0.

    if mode == 'cruise':
        if abs(lane_error) >= .35 or abs(heading_error) >= .35:
            return 0.
        severity = max((abs(lane_error) - cfg.lane_error_slow) / (cfg.lane_error_full_slow-cfg.lane_error_slow),
                       (abs(heading_error) - cfg.heading_slow) / (cfg.heading_full_slow-cfg.heading_slow),
                       (abs(angular_command) - cfg.turn_rate_slow) / (cfg.turn_rate_full_slow-cfg.turn_rate_slow))
        speed = cruise - (cruise - min(cruise, cfg.correction_speed)) * clamp(severity, 0., 1.)
    elif mode == 'lane_change':
        speed = min(cruise, cfg.lane_change_speed) * clamp(1 - max(0., abs(heading_error) - .25) / .65, 0., 1.)
    elif mode == 'finish':
        finish_cap = min(cruise, cfg.finish_speed) if remaining <= cfg.finish_slow_distance else cruise
        speed = finish_cap * clamp(1 - abs(heading_error) / .35, 0., 1.)
    else:
        return 0.

    if math.isfinite(obstacle_range):
        if obstacle_range < cfg.close_obstacle_distance:
            obstacle_cap = cfg.close_obstacle_speed
        else:
            low = switch_distance - .05
            fraction = clamp((obstacle_range-low)/(cfg.obstacle_slow_distance-low), 0., 1.)
            approach = min(cruise, cfg.obstacle_approach_speed)
            obstacle_cap = approach + (cruise-approach)*fraction
        # Brake early enough to reach the requested approach speed by the trigger.
        approach = min(cruise, cfg.obstacle_approach_speed)
        braking_cap = math.sqrt(approach**2 + 2*cfg.deceleration*max(0., obstacle_range-switch_distance))
        speed = min(speed, obstacle_cap, braking_cap)

    # A late requested slowdown cannot defeat the configured braking distance.
    finish_deceleration = min(cfg.deceleration, cfg.finish_deceleration)
    speed = min(speed, math.sqrt(2*finish_deceleration*remaining))
    if remaining <= cfg.finish_slow_distance:
        speed = min(speed, cfg.finish_speed)
    else:
        speed = min(speed, math.sqrt(cfg.finish_speed**2 + 2*finish_deceleration*(remaining-cfg.finish_slow_distance)))
    return max(0., speed)
