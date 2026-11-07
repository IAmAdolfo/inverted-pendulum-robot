"""Batch experiments using the EXACT compiled C controller and nonlinear PC plant.

This imports Simulation but does not launch its worker, browser, serial link,
or any physical hardware. The step sequence is deterministic and runs as
fast as the host allows, rather than waiting for real time.
"""
import argparse
import csv
import itertools
import math
from pathlib import Path

from native import build
from plant import motor
from server import Simulation


POLICIES = ("auto_stop", "warn_only", "balance_aware")
DEFAULT_ANGLES = (-15, -11, -10, -5, -1, 1, 5, 10, 11, 15)
DEFAULT_VOLTAGES = (8, 9, 10, 11.1, 12)
# A provisional strict equilibrium check, not a project acceptance requirement.
SETTLE = dict(position_m=0.02, speed_m_s=0.03, angle_deg=0.5,
              angular_rate_deg_s=2.0, hold_s=1.0)
FIELDNAMES = (
    "policy", "initial_angle_deg", "battery_V", "controller_build",
    "simulation_duration_s", "elapsed_s", "outcome", "balanced_at_end",
    "settled_1s", "settling_time_s", "failure_reason", "controller_status",
    "auto_stop", "auto_stop_time_s", "headroom_warning",
    "headroom_warning_time_s", "mode_c_assist_used",
    "peak_angle_abs_deg", "peak_opposite_lean_deg", "peak_lean_rate_abs_deg_s",
    "max_rover_speed_abs_m_s", "max_travel_abs_m", "final_position_m",
    "final_speed_m_s", "final_angle_deg", "final_lean_rate_deg_s",
    "max_requested_force_abs_N", "max_limited_force_abs_N",
    "saturated_sample_fraction", "max_command_current_abs_A",
    "max_plant_current_abs_A", "model_current_limit_A",
    "plant_current_limit_exceeded", "estimated_rms_current_A",
    "max_zero_pwm_brake_estimate_abs_A", "brake_estimate_over_model_limit",
    "notes",
)
TRACE_FIELDS = (
    "time_s", "position_m", "speed_m_s", "angle_deg", "lean_rate_deg_s",
    "requested_force_N", "limited_force_N", "applied_voltage_left_V",
    "applied_voltage_right_V", "modeled_command_current_left_A",
    "modeled_command_current_right_A", "predicted_current_left_A",
    "predicted_current_right_A", "zero_pwm_brake_estimate_A",
    "saturated", "headroom_warning", "assist_force_N",
    "force_shortfall_N", "abs_force_shortfall_N",
    "current_utilization_fraction", "predicted_brake_over_guideline",
    "brake_guideline_speed_m_s", "controller_status",
)


def within_settle_limits(x):
    return (abs(x[0]) <= SETTLE["position_m"]
            and abs(x[1]) <= SETTLE["speed_m_s"]
            and abs(math.degrees(x[2])) <= SETTLE["angle_deg"]
            and abs(math.degrees(x[3])) <= SETTLE["angular_rate_deg_s"])


def validate_case(controller, angle, voltage, duration, policy):
    c = controller.config
    if policy not in POLICIES:
        raise ValueError("Unknown headroom policy: " + str(policy))
    if not all(math.isfinite(v) for v in (angle, voltage, duration)):
        raise ValueError("Inputs must be finite")
    # At exactly 90 degrees, float32 C storage can round the nominal
    # pi/2 boundary slightly upward; reject it explicitly in degrees.
    if abs(angle) >= min(90.0, math.degrees(c["balance_failure_angle"])) - 1e-5:
        raise ValueError("Initial angle is at or beyond the fall boundary")
    if c["angle_limit"] > 0 and abs(math.radians(angle)) >= c["angle_limit"]:
        raise ValueError("Initial angle exceeds the optional tilt limit")
    if not c["battery_min"] <= voltage <= c["battery_max"]:
        raise ValueError("Voltage outside compiled PC controller limits")
    if not 0 < duration <= 60:
        raise ValueError("Duration must be 0 < seconds <= 60")


def run_case(controller, angle, voltage, policy, duration=10.0, trace_path=None):
    """Return one summary row. Stop at balance loss/fault/slowdown completion.

    The reported RMS is estimated from the algebraic motor model over simulated
    control intervals (not PWM-ripple current, and not a motor thermal rating).
    Brake estimate is the hypothetical zero-voltage current at sampled speeds.
    It is NOT a measured peak or the real stopped motor's current.
    """
    validate_case(controller, angle, voltage, duration, policy)
    sim = Simulation(controller)
    sim.headroom_policy = policy
    sim.initial = angle
    sim.battery = voltage
    sim.reset()
    c = controller.config
    dt = c["dt"]
    trace = []
    initial_sign = 1 if angle >= 0 else -1
    peak_angle = abs(angle)
    peak_opposite = 0.0
    peak_omega = 0.0
    peak_speed = 0.0
    peak_travel = 0.0
    max_request = 0.0
    max_applied = 0.0
    max_command_I = 0.0
    max_plant_I = 0.0
    max_brake_I = 0.0
    current_squared_time = [0.0, 0.0]
    total_current_time = 0.0
    n_applied = 0
    n_saturated = 0
    settled_since = 0.0 if within_settle_limits(sim.x) else None
    settling_time = None

    def observe_state():
        nonlocal peak_angle, peak_opposite, peak_omega, peak_speed
        nonlocal peak_travel, max_brake_I
        theta = math.degrees(sim.x[2])
        peak_angle = max(peak_angle, abs(theta))
        peak_opposite = max(peak_opposite, max(0.0, -initial_sign * theta))
        peak_omega = max(peak_omega, abs(math.degrees(sim.x[3])))
        peak_speed = max(peak_speed, abs(sim.x[1]))
        peak_travel = max(peak_travel, abs(sim.x[0]))
        _, brake = motor(sim.x, (0.0, 0.0), c)
        max_brake_I = max(max_brake_I, *(abs(a) for a in brake))
        return brake

    observe_state()
    # Never call Simulation.tick(): it runs a post-failure braking/contact
    # phase whose motion must not count as successful balancing.
    while sim.t < duration - 0.5 * dt and not (
            sim.status or sim.fell or sim.stop_complete):
        previous_time = sim.t
        previous_state = sim.x[:]
        sim.control_tick()
        elapsed = sim.t - previous_time
        brake = observe_state()
        if elapsed <= 0:
            break  # Fault before an applied plant interval, or completed stop.

        # Sample the modeled current at both ends of the held-voltage interval.
        # This is an approximation to RMS over each control interval, not a
        # measurement of PWM current or winding heating.
        _, amps_start = motor(previous_state, sim.command[2:4], c)
        _, amps_end = motor(sim.x, sim.command[2:4], c)
        for i in range(2):
            current_squared_time[i] += elapsed * (
                amps_start[i] ** 2 + amps_end[i] ** 2) / 2
        total_current_time += elapsed
        max_plant_I = max(max_plant_I, sim.interval_peak_current)
        max_command_I = max(max_command_I, *(abs(a) for a in sim.command[6:8]))
        max_request = max(max_request, abs(sim.command[0]))
        max_applied = max(max_applied, abs(sim.command[1]))
        n_applied += 1
        n_saturated += bool(sim.command[8])

        if within_settle_limits(sim.x):
            if settled_since is None:
                settled_since = sim.t
            if settling_time is None and sim.t - settled_since >= SETTLE["hold_s"] - 1e-8:
                settling_time = sim.t
        else:
            settled_since = None

        if trace_path is not None:
            _, amps = motor(sim.x, sim.command[2:4], c)
            trace.append(dict(
                time_s=sim.t, position_m=sim.x[0], speed_m_s=sim.x[1],
                angle_deg=math.degrees(sim.x[2]),
                lean_rate_deg_s=math.degrees(sim.x[3]),
                requested_force_N=sim.command[0],
                limited_force_N=sim.command[1],
                applied_voltage_left_V=sim.command[2],
                applied_voltage_right_V=sim.command[3],
                modeled_command_current_left_A=sim.command[6],
                modeled_command_current_right_A=sim.command[7],
                predicted_current_left_A=amps[0],
                predicted_current_right_A=amps[1],
                zero_pwm_brake_estimate_A=max(map(abs, brake)),
                saturated=int(bool(sim.command[8])),
                headroom_warning=int(sim.headroom_warning),
                assist_force_N=sim.balance_assist_force_N,
                force_shortfall_N=sim.command[0]-sim.command[1],
                abs_force_shortfall_N=abs(sim.command[0]-sim.command[1]),
                current_utilization_fraction=(
                    max(map(abs, sim.command[6:8]))/c["current_cap"]),
                predicted_brake_over_guideline=int(
                    max(map(abs, brake))>c["current_cap"]+1e-5),
                brake_guideline_speed_m_s=(
                    c["current_cap"]*c["R"]*c["radius"]/c["ke"]),
                controller_status=sim.status,
            ))

    if trace_path is not None:
        trace_path = Path(trace_path)
        trace_path.parent.mkdir(parents=True, exist_ok=True)
        with trace_path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, TRACE_FIELDS)
            writer.writeheader()
            writer.writerows(trace)

    # "Settled at end" requires an uninterrupted last second of tolerance.
    settled_at_end = (settled_since is not None
                      and sim.t - settled_since >= SETTLE["hold_s"] - 1e-8)
    finished_horizon = sim.t >= duration - max(dt, 1e-8)
    balanced = not (sim.status or sim.fell or sim.auto_stop or sim.stop_complete)
    success = finished_horizon and balanced and settled_at_end
    if sim.fell:
        outcome, reason = "fall", "angle_boundary"
    elif sim.status:
        outcome, reason = "controller_fault", "controller_status_" + str(sim.status)
    elif sim.auto_stop or sim.stop_complete:
        outcome, reason = "balancing_disengaged", "auto_slowdown"
    elif not finished_horizon:
        outcome, reason = "incomplete", "time_step_not_advanced"
    elif not settled_at_end:
        outcome, reason = "unsettled", "end_state_outside_tolerances"
    else:
        outcome, reason = "recovered", ""
    rms = (max(math.sqrt(max(0.0, total / total_current_time))
               for total in current_squared_time)
           if total_current_time else 0.0)

    return dict(
        policy=policy, initial_angle_deg=angle, battery_V=voltage,
        controller_build=controller.stamp[:12],
        simulation_duration_s=duration, elapsed_s=sim.t, outcome=outcome,
        balanced_at_end=int(finished_horizon and balanced),
        settled_1s=int(success),
        settling_time_s=settling_time if settling_time is not None else "",
        failure_reason=reason, controller_status=sim.status,
        auto_stop=int(sim.auto_stop),
        auto_stop_time_s=sim.auto_stop_time if sim.auto_stop_time is not None else "",
        headroom_warning=int(sim.headroom_warning),
        headroom_warning_time_s=(sim.headroom_warning_time
                                 if sim.headroom_warning_time is not None else ""),
        mode_c_assist_used=int(sim.balance_assist_ever),
        peak_angle_abs_deg=peak_angle, peak_opposite_lean_deg=peak_opposite,
        peak_lean_rate_abs_deg_s=peak_omega, max_rover_speed_abs_m_s=peak_speed,
        max_travel_abs_m=peak_travel,
        final_position_m=sim.x[0], final_speed_m_s=sim.x[1],
        final_angle_deg=math.degrees(sim.x[2]),
        final_lean_rate_deg_s=math.degrees(sim.x[3]),
        max_requested_force_abs_N=max_request,
        max_limited_force_abs_N=max_applied,
        saturated_sample_fraction=n_saturated / n_applied if n_applied else 0.0,
        max_command_current_abs_A=max_command_I,
        max_plant_current_abs_A=max_plant_I,
        model_current_limit_A=c["current_cap"],
        plant_current_limit_exceeded=int(sim.current_limit_exceeded),
        estimated_rms_current_A=rms,
        max_zero_pwm_brake_estimate_abs_A=max_brake_I,
        brake_estimate_over_model_limit=int(max_brake_I > c["current_cap"] + 1e-5),
        notes=("All motor currents modeled, not measured. RMS sampled at control "
               "interval endpoints; brake estimate hypothetical. Auto-stop "
               "disengages balancing; fault/post-stop motion excluded."),
    )


def write_sweep(controller, angles, voltages, policies, duration, output,
                trace_dir=None, announce=print):
    """Write one CSV summary for the full deterministic cross-product."""
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    outcomes = {}
    with output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, FIELDNAMES)
        writer.writeheader()
        for angle, voltage, policy in itertools.product(
                angles, voltages, policies):
            trace = None
            if trace_dir:
                name = (f"{policy}_angle_{angle:+g}_battery_{voltage:g}V.csv"
                        .replace("+", "pos").replace("-", "neg"))
                trace = Path(trace_dir) / name
            row = run_case(controller, angle, voltage, policy, duration, trace)
            writer.writerow(row)
            stream.flush()
            count += 1
            outcomes[row["outcome"]] = outcomes.get(row["outcome"], 0) + 1
            if count % 10 == 0:
                announce(f"Completed {count} cases...")
    return count, outcomes


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--angles", nargs="+", type=float, default=DEFAULT_ANGLES,
                        help="Initial signed lean, degrees (default: 10 angles)")
    parser.add_argument("--voltages", nargs="+", type=float,
                        default=DEFAULT_VOLTAGES,
                        help="Supply volts (default: 8 9 10 11.1 12)")
    parser.add_argument("--policies", nargs="+", choices=POLICIES,
                        default=POLICIES)
    parser.add_argument("--duration", type=float, default=10.0,
                        help="Maximum pre-failure experiment duration (s)")
    parser.add_argument("--output", type=Path,
                        default=Path(__file__).parent / "results" / "controller_sweep.csv")
    parser.add_argument("--trace-dir", type=Path, default=None,
                        help="Optional: save a per-step CSV for every case")
    args = parser.parse_args(argv)

    controller = build()  # Same compiled C path as dashboard. Windows only.
    for angle, voltage, policy in itertools.product(
            args.angles, args.voltages, args.policies):
        validate_case(controller, angle, voltage, args.duration, policy)
    total = len(args.angles) * len(args.voltages) * len(args.policies)
    print(f"Compiled C: {controller.stamp[:12]}; {total} cases; "
          f"dt={controller.config['dt']} s")
    count, outcomes = write_sweep(
        controller, args.angles, args.voltages, args.policies,
        args.duration, args.output, args.trace_dir)
    print(f"Wrote {count} cases to {args.output}")
    print("Outcomes: " + ", ".join(f"{name}={n}" for name, n in sorted(outcomes.items())))
    print("Unsettled does not mean fallen. All current/braking outputs are estimates.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
