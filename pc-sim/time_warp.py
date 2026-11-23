"""PC-only minimum-jerk time warp with a separate smooth LQR reference.

The raw quintic is mathematically correct; it is evaluated at virtual phase
tau, where tau_dot = clock_rate in [0, 1]. Its physical-time derivatives:
    q_dot = q_tau * clock_rate
    q_ddot = q_tautau * clock_rate**2 + q_tau * clock_rate_dot

Earlier experiments used alpha simultaneously as time-warp rate and blend
weight, then differentiated that blend into a potentially huge LQR velocity
command alpha_dot*(q-x). Here the two concerns are separate:

1) clock_rate schedules progress along the raw quintic and can slow/freeze
2) tracking_weight controls a *target*, never directly an LQR reference
3) a bounded-jerk reference integrator approaches that target smoothly,
   producing mutually consistent position, velocity and acceleration signals.

The rate/acceleration/jerk limits and filtering constants are provisional,
NOT tuned for final rover mass, motor limits or pendulum recovery dynamics.
Only position/velocity references go to the shared compiled C LQR.
No feedforward force; no physical motor commands; no STM32 changes.
"""
from dataclasses import dataclass
import math
from minimum_jerk import MinimumJerk


@dataclass(frozen=True)
class WarpSnapshot:
    enabled: bool
    phase_s: float
    duration_s: float
    rate: float
    position_ref_m: float
    velocity_ref_m_s: float
    acceleration_ref_m_s2: float
    frozen_for_balance: bool
    completed: bool
    rate_derivative_s_inv: float = 0.0
    rate_second_derivative_s_inv2: float = 0.0
    raw_position_ref_m: float = 0.0
    raw_velocity_ref_m_s: float = 0.0
    raw_acceleration_ref_m_s2: float = 0.0
    tracking_weight: float = 0.0
    time_warp_enabled: bool = True


class TimeWarpedTrajectory:
    """Stateful generator: exactly one step per simulated controller tick."""

    CLOCK_NATURAL_FREQUENCY_RAD_S = 8.0
    CLOCK_MAX_RATE_DOT_PER_S = 2.0

    # Provisional reference limits. Keep independent of the quintic clock.
    MAX_REFERENCE_SPEED_M_S = 0.8
    MAX_REFERENCE_ACCEL_M_S2 = 0.6
    MAX_REFERENCE_JERK_M_S3 = 2.0
    POSITION_CATCHUP_GAIN_S_INV = 0.8
    VELOCITY_RESPONSE_S = 0.4
    TRACKING_WEIGHT_TAU_S = 0.35

    def __init__(self, enabled=False, distance_m=5.0, duration_s=8.0, time_warp_enabled=True):
        self.configure(enabled, distance_m, duration_s, time_warp_enabled)

    def configure(self, enabled, distance_m, duration_s, time_warp_enabled=True):
        if type(time_warp_enabled) is not bool:
            raise ValueError('time_warp_enabled must be boolean')
        self.time_warp_enabled = time_warp_enabled
        if type(enabled) is not bool:
            raise ValueError("enabled must be true or false")
        if (not math.isfinite(distance_m) or abs(distance_m) > 20
                or not math.isfinite(duration_s) or not 1 <= duration_s <= 120):
            raise ValueError("Distance must be within ±20 m and duration 1–120 s")
        self.enabled = enabled
        self.distance_m = distance_m
        self.duration_s = duration_s
        self.reset()

    def reset(self):
        self.profile = MinimumJerk(0.0, self.distance_m, self.duration_s)
        self.phase_s = 0.0
        self.rate = 0.0
        self.rate_dot = 0.0
        self.rate_ddot = 0.0
        self.tracking_weight = 0.0
        self.raw_position_ref_m = 0.0
        self.raw_velocity_ref_m_s = 0.0
        self.raw_acceleration_ref_m_s2 = 0.0
        self.position_ref_m = 0.0
        self.velocity_ref_m_s = 0.0
        self.acceleration_ref_m_s2 = 0.0
        self.frozen_for_balance = False

    def snapshot(self):
        return WarpSnapshot(
            enabled=self.enabled, phase_s=self.phase_s,
            duration_s=self.duration_s, rate=self.rate,
            position_ref_m=self.position_ref_m,
            velocity_ref_m_s=self.velocity_ref_m_s,
            acceleration_ref_m_s2=self.acceleration_ref_m_s2,
            frozen_for_balance=self.frozen_for_balance,
            completed=self.phase_s >= self.duration_s,
            rate_derivative_s_inv=self.rate_dot,
            rate_second_derivative_s_inv2=self.rate_ddot,
            raw_position_ref_m=self.raw_position_ref_m,
            raw_velocity_ref_m_s=self.raw_velocity_ref_m_s,
            raw_acceleration_ref_m_s2=self.raw_acceleration_ref_m_s2,
            tracking_weight=self.tracking_weight,
            time_warp_enabled=self.time_warp_enabled)

    @staticmethod
    def _clip(value, lower, upper):
        return max(lower, min(upper, value))

    def step(self, x, dt, saturation=False, headroom=False,
             base_acceleration_m_s2=0.0):
        """Return (position, velocity, 0, 0) to LQR; acceleration diagnostic.

        The generated *effective* position is an integral of effective
        velocity. Effective acceleration is the actual discrete change of
        velocity per time step, so the signals remain consistent.
        """
        # Validate inputs even with trajectory tracking disabled. Otherwise
        # an invalid controller interval would silently pass this interface.
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("Invalid controller sample time")
        if len(x) < 4 or not all(math.isfinite(z) for z in x[:4]):
            raise ValueError("Invalid rover state")
        if not math.isfinite(base_acceleration_m_s2):
            raise ValueError("Invalid simulated base acceleration")
        if not self.enabled:
            return (0.0, 0.0, 0.0, 0.0)

        if not self.time_warp_enabled:
            # Unwarped baseline: evaluate the same quintic at real simulation
            # time; do not gate or blend its reference by pendulum conditions.
            self.phase_s = min(self.duration_s, self.phase_s + dt)
            raw = self.profile.evaluate(self.phase_s)
            self.rate = 0.0 if self.phase_s >= self.duration_s else 1.0
            self.rate_dot = self.rate_ddot = 0.0
            self.raw_position_ref_m = self.position_ref_m = raw.position
            self.raw_velocity_ref_m_s = self.velocity_ref_m_s = raw.velocity
            self.raw_acceleration_ref_m_s2 = self.acceleration_ref_m_s2 = raw.acceleration
            self.tracking_weight = 1.0
            self.frozen_for_balance = False
            return (raw.position, raw.velocity, 0.0, 0.0)

        lean = abs(math.degrees(x[2]))
        lean_rate = abs(math.degrees(x[3]))
        angle_gate = self._clip((8.0-lean)/5.0, 0.0, 1.0)
        rate_gate = self._clip((100.0-lean_rate)/70.0, 0.0, 1.0)
        desired_clock_rate = min(angle_gate, rate_gate)
        if saturation or headroom:
            desired_clock_rate = min(desired_clock_rate, 0.25)

        # Smooth the virtual clock, retaining the ability to freeze.
        prior_rate = self.rate
        w = self.CLOCK_NATURAL_FREQUENCY_RAD_S
        desired_ddot = w*w*(desired_clock_rate-self.rate) - 2*w*self.rate_dot
        next_dot = self._clip(
            self.rate_dot + dt*desired_ddot,
            -self.CLOCK_MAX_RATE_DOT_PER_S,
            self.CLOCK_MAX_RATE_DOT_PER_S)
        next_rate = self._clip(
            self.rate + 0.5*dt*(self.rate_dot+next_dot), 0.0, 1.0)
        if ((next_rate <= 0.0 and next_dot < 0.0) or
                (next_rate >= 1.0 and next_dot > 0.0)):
            next_dot = 0.0
        self.rate_ddot = (next_dot-self.rate_dot)/dt
        self.rate_dot = next_dot
        self.rate = next_rate
        if self.phase_s < self.duration_s:
            self.phase_s = min(
                self.duration_s, self.phase_s + dt*0.5*(prior_rate+self.rate))

        raw = self.profile.evaluate(self.phase_s)
        self.raw_position_ref_m = raw.position
        self.raw_velocity_ref_m_s = raw.velocity*self.rate
        self.raw_acceleration_ref_m_s2 = (
            raw.acceleration*self.rate**2 + raw.velocity*self.rate_dot)

        # The tracking/blending decision is NOT the trajectory clock itself.
        # Smooth separately; inhibited tracking moves the target toward
        # the current simulated rover, but NEVER directly forces LQR p/v.
        desired_weight = min(angle_gate, rate_gate)
        if saturation or headroom:
            desired_weight = min(desired_weight, 0.25)
        smoothing = dt/(self.TRACKING_WEIGHT_TAU_S+dt)
        self.tracking_weight += smoothing*(desired_weight-self.tracking_weight)
        weight = self._clip(self.tracking_weight, 0.0, 1.0)
        target_position = weight*raw.position+(1.0-weight)*x[0]
        target_velocity = (
            weight*self.raw_velocity_ref_m_s + (1.0-weight)*x[1])

        # Separate, explicitly rate-limited reference manager.
        target_velocity += self.POSITION_CATCHUP_GAIN_S_INV * (
            target_position-self.position_ref_m)
        target_velocity = self._clip(
            target_velocity,
            -self.MAX_REFERENCE_SPEED_M_S,
            self.MAX_REFERENCE_SPEED_M_S)
        desired_accel = self._clip(
            (target_velocity-self.velocity_ref_m_s)/self.VELOCITY_RESPONSE_S,
            -self.MAX_REFERENCE_ACCEL_M_S2,
            self.MAX_REFERENCE_ACCEL_M_S2)
        previous_accel = self.acceleration_ref_m_s2
        new_accel = self._clip(
            desired_accel,
            previous_accel-self.MAX_REFERENCE_JERK_M_S3*dt,
            previous_accel+self.MAX_REFERENCE_JERK_M_S3*dt)
        old_velocity = self.velocity_ref_m_s
        new_velocity = old_velocity+dt*new_accel
        # Desired speed is capped before the acceleration/jerk filters.
        # A small transient overshoot is preferable to abruptly zeroing
        # acceleration and violating the jerk continuity constraint.
        self.position_ref_m += 0.5*dt*(old_velocity+new_velocity)
        self.velocity_ref_m_s = new_velocity
        self.acceleration_ref_m_s2 = (
            (new_velocity-old_velocity)/dt)
        self.frozen_for_balance = self.rate < 0.05
        return (self.position_ref_m, self.velocity_ref_m_s, 0.0, 0.0)
