"""Mass-independent, balance-priority time warp and consistent LQR references.

The *quintic polynomial* was correct. The earlier effective reference mixed
  p_eff = alpha*p_quintic + (1-alpha)*p_rover
with a velocity that was NOT its derivative. This implementation uses
analytic chain/product rules for p_eff, v_eff and a_eff. No force feedforward.

The raw quintic is parameterized by virtual time tau:
  d(tau)/dt = alpha
  q_dot = q_tau * alpha
  q_ddot = q_tautau * alpha**2 + q_tau * alpha_dot

The effective balance-priority blend is:
  p_eff = alpha*q + (1-alpha)*x
  v_eff = alpha**2*q_tau + (1-alpha)*xdot + alpha_dot*(q-x)
  a_eff = alpha**3*q_tautau + 3*alpha*alpha_dot*q_tau
          + (1-alpha)*xddot - 2*alpha_dot*xdot
          + alpha_ddot*(q-x)

Here x/xdot/xddot are the rover's simulated longitudinal position, speed,
and acceleration. The alpha transition is rate-smoothed instead of suddenly
jumping, but no finite-step model is an exact continuous trajectory at the
instant an input (lean/saturation) changes. Acceleration is diagnostic;
the C LQR receives only p_eff and v_eff.

PC SIMULATION ONLY. This does not retune gains or establish hardware safety.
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


class TimeWarpedTrajectory:
    """Advance once per controller tick with the same longitudinal state."""

    # Provisional clock-transition characteristics, NOT tuned to the rover.
    # A second-order filter makes the clock rate continuous at guard changes.
    CLOCK_NATURAL_FREQUENCY_RAD_S = 8.0
    CLOCK_MAX_RATE_DOT_PER_S = 2.0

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
        self.rate = 0.0
        self.rate_dot = 0.0
        self.rate_ddot = 0.0
        self.raw_position_ref_m = 0.0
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
            raw_position_ref_m=self.raw_position_ref_m)

    def step(self, x, dt, saturation=False, headroom=False,
             base_acceleration_m_s2=0.0):
        """Return (position_ref, velocity_ref, 0, 0) to the existing C LQR.

        Acceleration is computed and published for consistency diagnostics,
        NOT supplied as a feedforward force. When base acceleration is
        supplied, it must be the plant's instantaneous simulated value.
        """
        if not self.enabled:
            return (0.0, 0.0, 0.0, 0.0)
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("Invalid controller sample time")
        if len(x) < 4 or not all(math.isfinite(z) for z in x[:4]):
            raise ValueError("Invalid rover state")
        if not math.isfinite(base_acceleration_m_s2):
            raise ValueError("Invalid simulated base acceleration")

        angle = abs(math.degrees(x[2]))
        angle_rate = abs(math.degrees(x[3]))
        angle_factor = max(0.0, min(1.0, (8.0-angle)/5.0))
        rate_factor = max(0.0, min(1.0, (100.0-angle_rate)/70.0))
        target_rate = min(angle_factor, rate_factor)
        if saturation or headroom:
            target_rate = min(target_rate, 0.25)
        # At completion, hold the *final position target* while healthy.
        # Rate still describes tracking authority/blend here: forcing it
        # to zero would make the final target follow the rover instead of
        # holding the destination. Balance guards can still reduce it.

        # Smooth second-order critical-damping response of the trajectory
        # clock to a changing guard. We cap |d(alpha)/dt| so trajectory
        # position does not jump when balancing priority takes over.
        old_rate = self.rate
        w = self.CLOCK_NATURAL_FREQUENCY_RAD_S
        requested_ddot = w*w*(target_rate-self.rate) - 2*w*self.rate_dot
        candidate_dot = self.rate_dot + dt*requested_ddot
        max_dot = self.CLOCK_MAX_RATE_DOT_PER_S
        candidate_dot = max(-max_dot, min(max_dot, candidate_dot))
        candidate_rate = old_rate + 0.5*dt*(self.rate_dot+candidate_dot)
        candidate_rate = max(0.0, min(1.0, candidate_rate))
        if ((candidate_rate == 0.0 and candidate_dot < 0.0) or
                (candidate_rate == 1.0 and candidate_dot > 0.0)):
            candidate_dot = 0.0
        self.rate_ddot = (candidate_dot-self.rate_dot)/dt
        self.rate_dot = candidate_dot
        self.rate = candidate_rate

        if self.phase_s < self.duration_s:
            self.phase_s = min(
                self.duration_s, self.phase_s + dt*0.5*(old_rate+self.rate))
        if self.phase_s >= self.duration_s:
            # Quintic endpoint derivatives are zero, independently of rate.
            self.phase_s = self.duration_s

        raw = self.profile.evaluate(self.phase_s)
        q = raw.position
        q_tau = raw.velocity
        q_tautau = raw.acceleration
        a = self.rate
        da = self.rate_dot
        dda = self.rate_ddot
        pos, vel = x[0], x[1]
        self.raw_position_ref_m = q
        self.position_ref_m = a*q + (1.0-a)*pos
        self.velocity_ref_m_s = (
            a*a*q_tau + (1.0-a)*vel + da*(q-pos))
        self.acceleration_ref_m_s2 = (
            a**3*q_tautau + 3.0*a*da*q_tau
            + (1.0-a)*base_acceleration_m_s2
            - 2.0*da*vel + dda*(q-pos))
        self.frozen_for_balance = a < 0.05
        return (self.position_ref_m, self.velocity_ref_m_s, 0.0, 0.0)
