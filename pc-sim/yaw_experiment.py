"""Offline yaw-control experiment, not connected to live LQR or hardware.

Run: python pc-sim/yaw_experiment.py --output pc-sim/results/yaw_turn.csv
A deliberately simplified yaw inertia/damping/scrub model validates software
signs and reference behavior; it does NOT establish physical stability.
"""
import argparse
import csv
import math
from pathlib import Path

from yaw_guidance import (Drivetrain, MinimumJerkHeading, YawController,
                          YawGains, allocate_balance_first)


def run(output, duration_s=5.0, dt_s=.01, scrub_Nm=.12,
        current_budget_A=1.375, track_width_m=.35):
    """Offline illustrative 90-degree pivot, zero requested forward force."""
    if not all(math.isfinite(v) for v in (
            duration_s, dt_s, scrub_Nm, current_budget_A, track_width_m)):
        raise ValueError("Parameters must be finite")
    if (duration_s <= 0 or dt_s <= 0 or dt_s > .1
            or scrub_Nm < 0 or current_budget_A < 0 or track_width_m <= 0):
        raise ValueError("Invalid simulation parameters")
    drivetrain = Drivetrain(track_width_m, .0485, .2496238182, 2)
    # Placeholder yaw inertia and gains; not measured on the real rover.
    yaw_inertia = .65
    heading = MinimumJerkHeading(0, -math.pi/2, duration_s)
    controller = YawController(YawGains(1.8, 1.7, yaw_inertia, 1.2))
    psi, rate = 0.0, 0.0
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('w', newline='', encoding='utf-8') as handle:
        writer = csv.writer(handle)
        writer.writerow(('time_s', 'heading_ref_deg', 'heading_actual_deg',
                         'yaw_rate_ref_deg_s', 'yaw_rate_actual_deg_s',
                         'requested_yaw_moment_Nm', 'applied_yaw_moment_Nm',
                         'left_current_model_A', 'right_current_model_A',
                         'turning_limited'))
        for i in range(math.ceil((duration_s+3)/dt_s)+1):
            t = i*dt_s
            ref = heading.evaluate(t)
            moment = controller.command(ref, psi, rate)
            allocation = allocate_balance_first(
                0.0, moment, current_budget_A, current_budget_A, drivetrain)
            writer.writerow((t, math.degrees(ref.heading_rad), math.degrees(psi),
                             math.degrees(ref.yaw_rate_rad_s), math.degrees(rate),
                             moment, allocation.moment_applied_Nm,
                             allocation.motor_current_left_A,
                             allocation.motor_current_right_A,
                             int(allocation.turning_limited)))
            # Opposing tire scrub and yaw damping: phenomenological only.
            resisting = (min(abs(allocation.moment_applied_Nm), scrub_Nm)
                         * math.copysign(1.0, rate)
                         if abs(rate)>1e-6 else 0.0)
            angular_accel = ((allocation.moment_applied_Nm - resisting
                              - .12*rate)/yaw_inertia)
            psi += rate*dt_s + .5*angular_accel*dt_s**2
            rate += angular_accel*dt_s
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path,
                        default=Path(__file__).parent/'results/yaw_turn.csv')
    parser.add_argument('--duration', type=float, default=5.0)
    parser.add_argument('--scrub', type=float, default=.12)
    args = parser.parse_args()
    path = run(args.output, duration_s=args.duration, scrub_Nm=args.scrub)
    print('Wrote illustrative yaw telemetry:', path)
    print('No STM32 changes. No measured motor currents or validated scrub model.')


if __name__ == '__main__':
    main()
