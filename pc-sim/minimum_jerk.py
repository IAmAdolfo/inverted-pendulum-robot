"""Mass-independent, rest-to-rest quintic minimum-jerk reference trajectories.

The generator outputs desired scalar position/velocity/acceleration and optional
jerk; it does NOT balance the pendulum, run a motor, or send PWM commands.
Its output units are the same spatial/angular units as start and end.

For motion with zero endpoint velocity and acceleration:
    u = (t - start_time) / duration
    s(u) = 10u^3 - 15u^4 + 6u^5
    p_ref = p0 + (p1-p0) * s(u)
    v_ref = (p1-p0) / T * (30u^2 - 60u^3 + 30u^4)
    a_ref = (p1-p0) / T^2 * (60u - 180u^2 + 120u^3)
    j_ref = (p1-p0) / T^3 * (60 - 360u + 360u^2)

Values are held at p0 before start_time and p1 after end_time, with zero
velocity, acceleration and jerk outside the active interval. Acceleration
and velocity are continuous at the boundaries; jerk is not necessarily
continuous when transitioning into or out of the trajectory.

This is a *kinematic reference*, not proof that a motor-limited inverted
pendulum rover can track the maneuver. No rover dynamics or mass assumed.
"""
from dataclasses import dataclass
import argparse
import csv
import math
from pathlib import Path


@dataclass(frozen=True)
class Reference:
    """Scalar reference and its first three time derivatives."""
    position: float
    velocity: float
    acceleration: float
    jerk: float


@dataclass(frozen=True)
class MinimumJerk:
    """Fixed-endpoint rest-to-rest quintic trajectory in any consistent units."""

    start: float
    end: float
    duration: float
    start_time: float = 0.0

    def __post_init__(self):
        values = (self.start, self.end, self.duration, self.start_time)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("All trajectory parameters must be finite")
        if self.duration <= 0:
            raise ValueError("duration must be strictly positive")
        if not math.isfinite(self.start_time + self.duration):
            raise ValueError("trajectory end time must be finite")
        if not math.isfinite(self.end - self.start):
            raise ValueError("trajectory displacement must be finite")

    @property
    def end_time(self):
        return self.start_time + self.duration

    def evaluate(self, time_s):
        """Return reference at absolute time_s; clamp before/after motion."""
        if not math.isfinite(time_s):
            raise ValueError("time_s must be finite")

        if time_s <= self.start_time:
            return Reference(self.start, 0.0, 0.0, 0.0)
        if time_s >= self.end_time:
            return Reference(self.end, 0.0, 0.0, 0.0)

        u = (time_s - self.start_time) / self.duration
        displacement = self.end - self.start
        t = self.duration

        # Horner form reduces avoidable floating-point operations.
        position = self.start + displacement * u**3 * (10 + u * (-15 + 6*u))
        velocity = displacement / t * (30*u*u * (1-u)**2)
        acceleration = displacement / (t*t) * (60*u * (1-u) * (1-2*u))
        jerk = displacement / (t*t*t) * (60 - 360*u + 360*u*u)
        return Reference(position, velocity, acceleration, jerk)

    def sample(self, step_s):
        """Yield (absolute time, reference) including both endpoints exactly."""
        if not math.isfinite(step_s) or step_s <= 0:
            raise ValueError("step_s must be positive and finite")
        # Compute each timestamp from its index, not cumulative addition.
        count = math.ceil(self.duration / step_s)
        if count > 1_000_000:
            raise ValueError("requested more than 1,000,000 samples")
        for index in range(count):
            time_s = self.start_time + index * step_s
            if time_s >= self.end_time:
                break
            yield time_s, self.evaluate(time_s)
        yield self.end_time, self.evaluate(self.end_time)


def export_csv(trajectory, path, step_s=0.01):
    """Export a deterministic time-series CSV with explicit derivative units."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(("time_s", "position_ref", "velocity_ref",
                         "acceleration_ref", "jerk_ref"))
        for time_s, ref in trajectory.sample(step_s):
            writer.writerow((time_s, ref.position, ref.velocity,
                             ref.acceleration, ref.jerk))
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start", type=float, default=0.0,
                        help="Starting position (default 0)")
    parser.add_argument("--end", type=float, default=5.0,
                        help="Ending position (default 5; use meters for travel)")
    parser.add_argument("--duration", type=float, default=8.0,
                        help="Movement duration in seconds (default 8)")
    parser.add_argument("--start-time", type=float, default=0.0,
                        help="Absolute start time in seconds (default 0)")
    parser.add_argument("--step", type=float, default=0.01,
                        help="Sampling interval in seconds (default 0.01)")
    parser.add_argument("--output", type=Path,
                        default=Path(__file__).parent / "results" /
                        "minimum_jerk_5m.csv")
    args = parser.parse_args(argv)
    try:
        profile = MinimumJerk(args.start, args.end, args.duration, args.start_time)
        path = export_csv(profile, args.output, args.step)
    except ValueError as exc:
        parser.error(str(exc))
    peak_speed = abs(args.end-args.start) * 1.875 / args.duration
    peak_accel = abs(args.end-args.start) * (10 / math.sqrt(3)) / args.duration**2
    print(f"Reference CSV: {path}")
    print(f"Distance/angle change: {args.end-args.start:.4g} user units")
    print(f"Nominal peak |velocity|: {peak_speed:.5g} units/s")
    print(f"Nominal peak |acceleration|: {peak_accel:.5g} units/s^2")
    print("Reference only: no controller connection, motor output, or hardware validation.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
