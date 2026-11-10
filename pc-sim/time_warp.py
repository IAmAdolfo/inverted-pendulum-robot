"""Balance-priority time warp for a scalar quintic position reference.

This experimental policy is **PC simulation only**. It does not prove stable
tracking and does not change the shared C controller, limits or STM32 firmware.

The virtual clock progresses by factor alpha in [0, 1]:
  phase_time_next = min(T, phase_time + dt * alpha)
  position = quintic(phase_time_next)
  velocity = dp/dphase_time * alpha
Angle/rate and prior saturation reduce alpha; the filter prevents rapid
clock changes. No mass or motor torque is assumed.

When tracking is inhibited, we blend the commanded position toward current
rover position (balance-focused reference) to avoid chasing a distant waypoint.
The blend is gradual in alpha, but still an experimental control policy.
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


class TimeWarpedTrajectory:
    """Stateful scheduler; call step exactly once per C controller tick."""

    def __init__(self, enabled=False, distance_m=5.0, duration_s=8.0):
        self.configure(enabled, distance_m, duration_s)

    def configure(self, enabled, distance_m, duration_s):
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
        self.rate = 0.0 if self.enabled else 0.0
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
            completed=self.phase_s >= self.duration_s)

    def step(self, x, dt, saturation=False, headroom=False):
        """Advance virtual time, output (position, velocity, 0, 0).

        Do not call during a fault or normal stopping. Only the C controller
        may generate motor voltages. No feedforward force is applied.
        """
        if not self.enabled:
            return (0.0, 0.0, 0.0, 0.0)
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("Invalid controller sample time")
        if len(x) < 4 or not all(math.isfinite(z) for z in x[:4]):
            raise ValueError("Invalid rover state")

        angle = abs(math.degrees(x[2]))
        angle_rate = abs(math.degrees(x[3]))

        # Full progress under small errors. Freeze the reference-clock
        # once lean reaches 8 deg or angular rate reaches 100 deg/s.
        angle_factor = max(0.0, min(1.0, (8.0-angle)/5.0))
        rate_factor = max(0.0, min(1.0, (100.0-angle_rate)/70.0))
        target_rate = min(angle_factor, rate_factor)
        if saturation:
            target_rate = min(target_rate, 0.25)
        if headroom:
            target_rate = min(target_rate, 0.25)

        # Critically asymmetric smoothing: decelerate immediately for
        # balance problems, ramp back up over ~0.35 s.
        if target_rate < self.rate:
            self.rate = target_rate
        else:
            self.rate += (target_rate-self.rate)*dt/(0.35+dt)
        self.rate = max(0.0, min(1.0, self.rate))
        if self.phase_s < self.duration_s:
            self.phase_s = min(self.duration_s, self.phase_s + dt*self.rate)
        else:
            self.rate = 0.0

        raw = self.profile.evaluate(self.phase_s)
        # Small alpha ⇒ prioritize balancing, not a distant tracking error.
        self.position_ref_m = self.rate*raw.position + (1-self.rate)*x[0]
        self.velocity_ref_m_s = self.rate*raw.velocity
        # This is the nominal chained acceleration excluding alpha_dot.
        # We DO NOT use it for feedforward or claim it is an exact
        # acceleration of the blend with the live rover position.
        self.acceleration_ref_m_s2 = self.rate**2 * raw.acceleration
        self.frozen_for_balance = self.rate < 0.05
        return (self.position_ref_m, self.velocity_ref_m_s, 0.0, 0.0)
