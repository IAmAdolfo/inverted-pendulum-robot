"""Simulation-only yaw guidance and force allocation for a four-motor skid-steer rover.

No motor commands are sent to hardware. The existing four-state LQR is unchanged.
Positive yaw is counterclockwise (left); a right turn is -pi/2 radians.
Torque and current calculations use an ideal no-slip wheel model; skid-steer
scrub, inductance, transient braking and winding temperature are NOT modeled.
"""
from dataclasses import dataclass
import math
import ctypes as ct
from native import yaw_function
from minimum_jerk import MinimumJerk


def _finite(*values):
    if not all(math.isfinite(x) for x in values):
        raise ValueError("Inputs must be finite")


def wrap_angle(angle_rad):
    _finite(angle_rad)
    return (angle_rad + math.pi) % (2 * math.pi) - math.pi


@dataclass(frozen=True)
class HeadingReference:
    heading_rad: float
    yaw_rate_rad_s: float
    yaw_accel_rad_s2: float
    completed: bool


class MinimumJerkHeading:
    """Unwrapped heading reference; accepts signed relative turns >180 degrees."""

    def __init__(self, start_heading_rad=0.0, turn_rad=-math.pi / 2,
                 duration_s=5.0, start_time_s=0.0):
        _finite(start_heading_rad, turn_rad, duration_s, start_time_s)
        self.profile = MinimumJerk(start_heading_rad,
                                   start_heading_rad + turn_rad,
                                   duration_s, start_time_s)

    def evaluate(self, time_s):
        v = self.profile.evaluate(time_s)
        return HeadingReference(v.position, v.velocity, v.acceleration,
                                time_s >= self.profile.end_time)


@dataclass(frozen=True)
class YawGains:
    kp_Nm_rad: float
    kd_Nm_s_rad: float
    yaw_inertia_kg_m2: float
    max_yaw_moment_Nm: float

    def __post_init__(self):
        _finite(self.kp_Nm_rad, self.kd_Nm_s_rad,
                self.yaw_inertia_kg_m2, self.max_yaw_moment_Nm)
        if (self.kp_Nm_rad < 0 or self.kd_Nm_s_rad < 0
                or self.yaw_inertia_kg_m2 <= 0
                or self.max_yaw_moment_Nm <= 0):
            raise ValueError("Invalid yaw-controller gains or limits")


class YawController:
    def __init__(self, gains):
        self.gains = gains

    def command(self, reference, heading_rad, yaw_rate_rad_s):
        _finite(reference.heading_rad, reference.yaw_rate_rad_s,
                reference.yaw_accel_rad_s2, heading_rad, yaw_rate_rad_s)
        g = self.gains
        out=ct.c_double()
        if not yaw_function()(g.kp_Nm_rad,g.kd_Nm_s_rad,g.yaw_inertia_kg_m2,
                g.max_yaw_moment_Nm,reference.heading_rad,reference.yaw_rate_rad_s,
                reference.yaw_accel_rad_s2,heading_rad,yaw_rate_rad_s,ct.byref(out)):
            raise ValueError("Shared yaw command rejected inputs")
        return out.value


@dataclass(frozen=True)
class Drivetrain:
    track_width_m: float
    wheel_radius_m: float
    wheel_torque_per_amp_Nm: float
    motors_per_side: int = 2

    def __post_init__(self):
        _finite(self.track_width_m, self.wheel_radius_m,
                self.wheel_torque_per_amp_Nm)
        if (self.track_width_m <= 0 or self.wheel_radius_m <= 0
                or self.wheel_torque_per_amp_Nm <= 0
                or type(self.motors_per_side) is not int
                or self.motors_per_side < 1):
            raise ValueError("Invalid drivetrain geometry/torque constant")


@dataclass(frozen=True)
class Allocation:
    force_left_N: float
    force_right_N: float
    moment_applied_Nm: float
    motor_current_left_A: float
    motor_current_right_A: float
    balance_force_shortfall_N: float
    turning_limited: bool


def allocate_balance_first(forward_force_N, yaw_moment_Nm,
                           max_current_left_A, max_current_right_A,
                           drivetrain):
    """Allocate balance force first, then turn in remaining wheel-force headroom.

    Explicitly limited to an ideal quasi-static torque-current model. The
    current ceilings are *caller-provided* permitted torque-producing currents,
    NOT measured currents or guaranteed hardware electrical protection.
    When balance force is infeasible, deliver the greatest feasible force with
    the same sign, and zero turning moment. No attempt to override limits.
    """
    _finite(forward_force_N, yaw_moment_Nm,
            max_current_left_A, max_current_right_A)
    if max_current_left_A < 0 or max_current_right_A < 0:
        raise ValueError("Current budgets must be nonnegative")

    d = drivetrain
    conversion = d.motors_per_side * d.wheel_torque_per_amp_Nm / d.wheel_radius_m
    out=(ct.c_double*7)()
    if not yaw_function(True)(forward_force_N,yaw_moment_Nm,max_current_left_A,
            max_current_right_A,d.track_width_m,conversion,out):
        raise ValueError("Shared yaw allocation rejected inputs")
    return Allocation(*out[:6],bool(out[6]))
