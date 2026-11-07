"""Generate an offline, readable A/B/C controller comparison without extra packages.

Uses the same compiled C model as controller_sweep.py, saves per-control-step
CSV traces and builds static, self-contained SVG-over-HTML charts. No browser
server, serial communications, physical motor, or STM32 is contacted.
"""
import argparse
import csv
import html
import math
from pathlib import Path

from controller_sweep import POLICIES, run_case, validate_case
from native import build

COLORS = {
    "auto_stop": "#bc5b29",
    "warn_only": "#2563eb",
    "balance_aware": "#0f8b77",
}
NAMES = {
    "auto_stop": "Mode A · auto-stop",
    "warn_only": "Mode B · warning",
    "balance_aware": "Mode C · balance-aware",
}
PANELS = (
    ("Pendulum lean", "angle_deg", "deg"),
    ("Rover velocity", "speed_m_s", "m/s"),
    ("Requested motor force", "requested_force_N", "N"),
    ("Delivered motor force", "limited_force_N", "N"),
    ("Model command-current magnitude", "modeled_command_current_left_A", "A"),
    ("Zero-PWM brake-current estimate (hypothetical)", "zero_pwm_brake_estimate_A", "A"),
    ("Force request shortfall (absolute)", "abs_force_shortfall_N", "N"),
    ("Mode C assisting force", "assist_force_N", "N"),
)


def fmt(value, digits=3):
    return f"{float(value):.{digits}f}"


def _limits(values):
    lo, hi = min(values), max(values)
    if abs(hi - lo) < 1e-9:
        pad = max(0.1, abs(hi) * .15)
    else:
        pad = (hi - lo) * .12
    return lo - pad, hi + pad


def chart_svg(title, field, unit, rows, duration, current_limit=None):
    """Safe SVG polylines. Values originate in local numeric CSV traces."""
    width, height = 730, 250
    left, right, top, bottom = 69, 19, 27, 43
    plot_w = width - left - right
    plot_h = height - top - bottom
    values = [float(row[field]) for seq in rows.values() for row in seq]
    if field == "modeled_command_current_left_A":
        values = [abs(v) for v in values]
    if field in ("zero_pwm_brake_estimate_A", "modeled_command_current_left_A"):
        values.extend((0.0, current_limit or 0.0))
    if not values:
        values = [0.0, 1.0]
    low, high = _limits(values)
    total = max(duration, 1e-8)

    def x(t):
        return left + float(t) / total * plot_w

    def y(v):
        return top + (high - v) / (high - low) * plot_h

    out = [
        f'<svg viewBox="0 0 {width} {height}" role="img" '
        f'aria-label="{html.escape(title, quote=True)}" '
        'xmlns="http://www.w3.org/2000/svg">',
        f'<rect x="0" y="0" width="{width}" height="{height}" fill="white"/>',
        f'<text x="{left}" y="17" class="chart-title">{html.escape(title)}</text>',
    ]
    for k in range(5):
        v = low + (high - low) * k / 4
        yy = y(v)
        out.extend((
            f'<line x1="{left}" y1="{yy:.2f}" x2="{width-right}" '
            f'y2="{yy:.2f}" stroke="#e4e9ed"/>',
            f'<text x="{left-8}" y="{yy+4:.2f}" text-anchor="end" '
            f'class="axis">{v:.2f}</text>',
        ))
    for k in range(6):
        t = total * k / 5
        xx = x(t)
        out.extend((
            f'<line x1="{xx:.2f}" y1="{top}" x2="{xx:.2f}" '
            f'y2="{height-bottom}" stroke="#edf0f4"/>',
            f'<text x="{xx:.2f}" y="{height-bottom+18}" '
            f'text-anchor="middle" class="axis">{t:.1f}</text>',
        ))
    out.append(
        f'<text x="{width/2}" y="{height-7}" text-anchor="middle" '
        'class="axis">Time (s)</text>'
    )
    if field in ("zero_pwm_brake_estimate_A", "modeled_command_current_left_A") \
            and current_limit is not None:
        threshold_y = y(current_limit)
        out.extend((
            f'<line x1="{left}" x2="{width-right}" '
            f'y1="{threshold_y:.2f}" y2="{threshold_y:.2f}" '
            'stroke="#c2410c" stroke-width="1.5" stroke-dasharray="5 4"/>',
            f'<text x="{width-right-5}" y="{threshold_y-5:.2f}" '
            f'text-anchor="end" class="axis" fill="#c2410c">'
            f'{current_limit:.3f} A modeled guideline</text>',
        ))

    for policy, trace in rows.items():
        if not trace:
            continue
        points = []
        for sample in trace:
            value = float(sample[field])
            if field == "modeled_command_current_left_A":
                value = abs(value)
            points.append(f'{x(sample["time_s"]):.2f},{y(value):.2f}')
        # Plot the actual run length, not a fabricated flat continuation.
        out.append(f'<polyline points="{" ".join(points)}" fill="none" '
                   f'stroke="{COLORS[policy]}" stroke-width="2.4" '
                   'stroke-linejoin="round" stroke-linecap="round"/>')
        if field == "abs_force_shortfall_N":
            for sample in trace:
                if int(sample["saturated"]):
                    value = float(sample[field])
                    out.append(f'<circle cx="{x(sample["time_s"]):.2f}" '
                               f'cy="{y(value):.2f}" r="1.1" '
                               f'fill="{COLORS[policy]}"/>')

    out.append("</svg>")
    return "\n".join(out)


def write_report(summary, traces, duration, angle, voltage, output, current_limit):
    out = Path(output)
    out.parent.mkdir(parents=True, exist_ok=True)
    metrics = (
        ("Outcome", "outcome", None),
        ("Duration simulated", "elapsed_s", "s"),
        ("Max |lean|", "peak_angle_abs_deg", "deg"),
        ("Opposite-direction lean", "peak_opposite_lean_deg", "deg"),
        ("Max |speed|", "max_rover_speed_abs_m_s", "m/s"),
        ("Max requested force", "max_requested_force_abs_N", "N"),
        ("Max limited force", "max_limited_force_abs_N", "N"),
        ("Allocator saturation", "saturated_sample_fraction", "fraction"),
        ("Max commanded current", "max_command_current_abs_A", "A"),
        ("Max predicted plant current", "max_plant_current_abs_A", "A"),
        ("Approximate modeled RMS current", "estimated_rms_current_A", "A"),
        ("Hypothetical max brake current", "max_zero_pwm_brake_estimate_abs_A", "A"),
    )
    policies = list(summary)
    headings = "".join(
        f'<th style="color:{COLORS[p]}">{html.escape(NAMES[p])}</th>'
        for p in policies)
    table_rows = []
    for name, key, unit in metrics:
        cells = []
        for policy in policies:
            val = summary[policy][key]
            display = str(val) if unit is None else f"{fmt(val)} {unit}"
            cells.append(f"<td>{html.escape(display)}</td>")
        table_rows.append(f'<tr><th scope="row">{html.escape(name)}</th>'
                          + "".join(cells) + "</tr>")

    plot_html = "\n".join(
        f'<div class="chart">{chart_svg(name, field, unit, traces, duration, current_limit)}</div>'
        for name, field, unit in PANELS
    )
    legend = " ".join(
        f'<span><i style="background:{COLORS[p]}"></i>'
        f'{html.escape(NAMES[p])}</span>' for p in policies)
    content = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Rover diagnostic comparison — {angle:+g} deg, {voltage:g} V</title>
<style>
body{{font:15px/1.5 system-ui,sans-serif;color:#24343b;background:#f5f7f7;
max-width:1120px;margin:30px auto;padding:0 20px}}
h1{{font-size:26px;margin-bottom:0}}.muted{{color:#586a73}}
.legend{{display:flex;gap:18px;flex-wrap:wrap;margin:18px 0}}
.legend span{{display:flex;align-items:center;gap:7px}}.legend i{{width:18px;height:5px;display:inline-block}}
.chart{{background:white;padding:9px 16px;margin:15px 0;border:1px solid #dce4e7;border-radius:9px}}
.chart svg{{display:block;width:100%;height:auto;max-height:360px}}
.chart-title{{font:600 14px system-ui;fill:#223138}}.axis{{font:11px system-ui;fill:#52656e}}
table{{background:white;border-collapse:collapse;width:100%;font-size:13px}}
th,td{{padding:8px 10px;border:1px solid #dce4e7;text-align:right}}
th:first-child{{text-align:left}}thead th{{background:#ecf1f1}}
.note{{background:#eef2f2;padding:12px 15px;border-radius:8px;margin:22px 0}}
</style></head><body>
<h1>Rover controller diagnostic comparison</h1>
<p class="muted">Same initial lean {angle:+g}&deg;, supply {voltage:g} V,
maximum {duration:g} simulated seconds; shared compiled C controller and nonlinear PC plant.</p>
<div class="legend">{legend}</div>
<h2>Outcomes and peak values</h2>
<table><thead><tr><th>Metric</th>{headings}</tr></thead>
<tbody>{''.join(table_rows)}</tbody></table>
<h2>Time histories</h2>
{plot_html}
<div class="note"><strong>Important limitations:</strong>
Motor current, RMS current, and zero-PWM braking current are <em>model estimates</em>,
not physical winding-current measurements. The orange horizontal line marks the
1.375 A modeled guideline, <em>not a verified instantaneous damage threshold</em>.
Braking plots show a hypothetical braking-current magnitude at the current wheel speed,
even when no braking was commanded. Curves stop at each policy's balancing termination;
we do not invent post-stop control data. Force shortfall is requested minus
limited controller force; its absolute value shows clipping, not its cause.
The two estimated current traces do not model inductance/PWM ripple or heat.
The plotted commanded current is the <em>left</em> model current magnitude;
the rover model gives equivalent commands to left and right during straight-line tests.
</div>
</body></html>"""
    out.write_text(content, encoding="utf-8")
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--angle", type=float, default=11.0,
                        help="Signed initial lean in degrees (default +11)")
    parser.add_argument("--voltage", type=float, default=12.0,
                        help="Supply voltage (default 12 V)")
    parser.add_argument("--duration", type=float, default=10.0,
                        help="Maximum simulated seconds (default 10)")
    parser.add_argument("--policies", nargs="+", choices=POLICIES,
                        default=POLICIES)
    parser.add_argument("--output-dir", type=Path,
                        default=Path(__file__).parent / "results" / "comparison")
    args = parser.parse_args(argv)
    controller = build()
    for policy in args.policies:
        validate_case(controller, args.angle, args.voltage, args.duration, policy)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    rows, traces = {}, {}
    for policy in args.policies:
        path = args.output_dir / f"{policy}_trace.csv"
        rows[policy] = run_case(controller, args.angle, args.voltage, policy,
                                duration=args.duration, trace_path=path)
        with path.open(newline="", encoding="utf-8") as stream:
            traces[policy] = list(csv.DictReader(stream))
        print(f"{NAMES[policy]}: {rows[policy]['outcome']}; "
              f"end {rows[policy]['elapsed_s']:.2f} s; "
              f"trace {path.name}")
    summary = args.output_dir / "comparison_summary.csv"
    with summary.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(next(iter(rows.values()))))
        writer.writeheader()
        writer.writerows(rows.values())
    output = write_report(rows, traces, args.duration, args.angle, args.voltage,
                          args.output_dir / "comparison.html",
                          controller.config["current_cap"])
    print(f"Comparison report: {output}")
    print("Open comparison.html in a browser; nothing is uploaded.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
