"""Deterministic, PC-only encoder velocity estimator comparison.

No STM32, serial connection, PWM, or motor actuation. Standard library only.
Synthetic trajectories are NOT a motor/rover plant or an LQR stability proof.
Run: py -3 pc-sim/encoder_estimator_benchmark.py
"""
from __future__ import annotations
import argparse
import csv
import math
from pathlib import Path
import random

DT = .01  # shared controller nominal interval, s
RADIUS_M = .0485
COUNTS_PER_REV = 1920
METERS_PER_COUNT = 2 * math.pi * RADIUS_M / COUNTS_PER_REV
SCENARIOS = ("stationary", "creep", "accelerate", "reverse", "step")


def truth_velocity(scenario: str, t: float) -> float:
    """Prescribed ground-truth wheel travel speed; not a physical motor model."""
    if scenario == "stationary":
        return 0.0
    if scenario == "creep":
        return .008 if t >= .3 else 0.0
    if scenario == "accelerate":
        if t < .4:
            return 0.0
        if t < 1.4:
            return .35 * (t - .4)
        if t < 2.7:
            return .35
        if t < 3.7:
            return .35 * (3.7 - t)
        return 0.0
    if scenario == "reverse":
        if t < .5:
            return 0.0
        if t < 1.7:
            return .25
        if t < 2.0:
            return .25 * (1 - 2 * (t - 1.7) / .3)
        if t < 3.3:
            return -.25
        return 0.0
    if scenario == "step":
        return 0.0 if t < .5 else .3 if t < 2.0 else 0.0
    raise ValueError("Unknown scenario: " + scenario)


def synthesize(scenario: str, *, duration: float = 4.0, seed: int = 21,
               jitter_s: float = 0.001, count_glitch_probability: float = 0.0):
    """Make (time, dt, count, exact velocity) samples using real elapsed dt.

    Count is rounded integrated position plus optional single-count measurement
    noise. Noise represents deliberately injected counter faults, NOT an actual
    guarantee of likely quadrature fault statistics.
    """
    if duration <= 0 or jitter_s < 0 or jitter_s >= DT or not 0 <= count_glitch_probability <= 1:
        raise ValueError("Invalid experiment parameters")
    if scenario not in SCENARIOS:
        raise ValueError("Unknown scenario")
    rng = random.Random(seed)
    t, position = 0.0, 0.0
    output = [(0.0, 0.0, 0, truth_velocity(scenario, 0.0))]
    while t < duration - 1e-12:
        dt = min(duration - t, DT + rng.uniform(-jitter_s, jitter_s))
        # Midpoint integration of the prescribed velocity; final truth is at
        # sample time (step changes are intentionally challenging).
        position += truth_velocity(scenario, t + dt / 2) * dt
        t += dt
        count = round(position / METERS_PER_COUNT)
        if rng.random() < count_glitch_probability:
            count += rng.choice((-1, 1))
        output.append((t, dt, count, truth_velocity(scenario, t)))
    return output


class RawEstimator:
    def __init__(self):
        self.prev_count = None

    def update(self, count: int, dt: float) -> float:
        if self.prev_count is None:
            self.prev_count = count
            return 0.0
        if dt <= 0:
            raise ValueError("dt must be positive")
        delta = count - self.prev_count
        self.prev_count = count
        return delta * METERS_PER_COUNT / dt


class LowPassEstimator:
    """Matches the STM32's dt/(tau+dt) low-pass after raw count velocity."""
    def __init__(self, tau_s: float = .03):
        if tau_s < 0:
            raise ValueError("tau_s must be nonnegative")
        self.raw, self.v, self.tau_s = RawEstimator(), 0.0, tau_s

    def update(self, count: int, dt: float) -> float:
        measured = self.raw.update(count, dt)
        if dt <= 0:
            return self.v  # only initial sample may have dt=0
        self.v += dt / (self.tau_s + dt) * (measured - self.v)
        return self.v


class WindowEstimator:
    """Position difference across N intervals; actual elapsed time used."""
    def __init__(self, intervals: int = 5):
        if intervals < 1:
            raise ValueError("intervals must be >= 1")
        self.intervals = intervals
        self.samples = []
        self.time = 0.0

    def update(self, count: int, dt: float) -> float:
        if dt < 0:
            raise ValueError("dt must be nonnegative")
        self.time += dt
        self.samples.append((self.time, count))
        if len(self.samples) > self.intervals + 1:
            self.samples.pop(0)
        start, end = self.samples[0], self.samples[-1]
        return (end[1] - start[1]) * METERS_PER_COUNT / (end[0] - start[0]) if end[0] > start[0] else 0.0


class AlphaBetaEstimator:
    """Constant-velocity alpha-beta state observer for measured count position.

    Parameters are experimental: no acceleration state, no gain tuning for
    pendulum feedback and no claim of optimality.
    """
    def __init__(self, alpha: float = .3, beta: float = .05):
        if not 0 < alpha <= 1 or not 0 < beta <= 1:
            raise ValueError("alpha/beta must be in (0,1]")
        self.alpha, self.beta = alpha, beta
        self.p = 0.0
        self.v = 0.0
        self.initialized = False

    def update(self, count: int, dt: float) -> float:
        measurement = count * METERS_PER_COUNT
        if not self.initialized:
            self.p = measurement
            self.initialized = True
            return 0.0
        if dt <= 0:
            raise ValueError("dt must be positive")
        prediction = self.p + self.v * dt
        residual = measurement - prediction
        self.p = prediction + self.alpha * residual
        self.v += self.beta * residual / dt
        return self.v


def candidates():
    return {
        "raw": RawEstimator(),
        "lowpass_30ms_current": LowPassEstimator(.03),
        "lowpass_15ms": LowPassEstimator(.015),
        "window_3": WindowEstimator(3),
        "window_5": WindowEstimator(5),
        "alpha_beta_030_005": AlphaBetaEstimator(.30, .05),
        "alpha_beta_050_010": AlphaBetaEstimator(.50, .10),
    }


def evaluate(scenario: str, *, seed: int = 21, jitter_s: float = .001,
             count_glitch_probability: float = 0.0, duration: float = 4.0):
    readings = synthesize(scenario, seed=seed, jitter_s=jitter_s,
                          count_glitch_probability=count_glitch_probability,
                          duration=duration)
    estimators = candidates()
    traces = []
    for t, dt, count, actual in readings:
        row = {"scenario": scenario, "time_s": t, "sample_dt_s": dt,
               "encoder_count": count, "truth_speed_m_s": actual}
        for name, estimator in estimators.items():
            row[name] = estimator.update(count, dt)
        traces.append(row)
    # Initial sample is uninformative for finite differences.
    metrics = {}
    for name in estimators:
        errors = [row[name] - row["truth_speed_m_s"] for row in traces[1:]]
        metrics[name] = {
            "rmse_m_s": math.sqrt(sum(e*e for e in errors)/len(errors)),
            "mae_m_s": sum(abs(e) for e in errors)/len(errors),
            "max_abs_error_m_s": max(abs(e) for e in errors),
        }
    return traces, metrics


def run(output_dir: Path, *, seed: int = 21, jitter_s: float = .001,
        count_glitch_probability: float = 0.0):
    output_dir.mkdir(parents=True, exist_ok=True)
    summary = []
    for scenario in SCENARIOS:
        traces, metrics = evaluate(scenario, seed=seed, jitter_s=jitter_s,
                                   count_glitch_probability=count_glitch_probability)
        with (output_dir / f"encoder_{scenario}.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(traces[0]))
            writer.writeheader()
            writer.writerows(traces)
        for name, metric in metrics.items():
            summary.append({"scenario": scenario, "estimator": name, **metric})
    with (output_dir / "encoder_estimator_summary.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(summary[0]))
        writer.writeheader()
        writer.writerows(summary)
    print("Offline encoder results:", output_dir)
    for scenario in SCENARIOS:
        group = [r for r in summary if r["scenario"] == scenario]
        # RMSE alone is not a sufficient control-system selection metric:
        # delay, transient force demand and closed-loop stability are untested.
        best = min(group, key=lambda r: r["rmse_m_s"])
        baseline = next(r for r in group if r["estimator"] == "lowpass_30ms_current")
        print(f"{scenario:12s} baseline RMSE={baseline['rmse_m_s']:.5f} m/s; "
              f"lowest RMSE={best['estimator']} ({best['rmse_m_s']:.5f} m/s)")
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path,
                        default=Path(__file__).resolve().parent / "results" / "encoder_estimators")
    parser.add_argument("--seed", type=int, default=21)
    parser.add_argument("--jitter-ms", type=float, default=1.0)
    parser.add_argument("--glitch-probability", type=float, default=0.0)
    args = parser.parse_args()
    run(args.output_dir, seed=args.seed, jitter_s=args.jitter_ms / 1000,
        count_glitch_probability=args.glitch_probability)
