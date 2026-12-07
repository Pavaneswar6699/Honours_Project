#!/usr/bin/env python3
"""Markdown tables of the SILS campaign, read from results/<batch>_aggregate.json and _truth_aggregate.json.

Usage (project root):  python3 experiments/sils/summarise_campaign.py > results/campaign_tables.md
                       python3 experiments/sils/summarise_campaign.py --update-doc   (tables into docs/results.md)
The tables in docs/results.md are this script's output (no hand-typed values).
Batches without results are listed as missing, not skipped silently.
"""
import csv
import json
import math
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
BATCHES = {
    "Quadrotor (quad_square: 4 WPs, 0.5 m sphere, 1 s hold)": [
        ("quad_wind0", "nominal, Gazebo x500"),
        ("quad_wind5E", "wind 5 m/s towards E"),
        ("quad_noise10", "IMU + baro noise x10"),
        ("quad_wind5E_baro", "wind 5 m/s, EKF2 baro height ref."),
        ("quad_sih", "PX4 SIH model (no Gazebo)"),
    ],
    "Fixed-wing (fw_rectangle: 300x200 m, 30 m acceptance)": [
        ("fw_wind0", "nominal, Gazebo rc_cessna"),
        ("fw_mavros", "nominal, MAVROS link"),
        ("fw_inflight_wind0", "airspeed sensor off in flight"),
        ("fw_inflight_wind5E", "airspeed off + wind 5 m/s towards E"),
        ("fw_inflight_noise10", "airspeed off + noise x10"),
        ("fw_sih", "PX4 SIH model (0.3 kg plane)"),
    ],
}
COLS = [  # (source, key, header)
    ("agg", "mission_time_s", "Mission time [s]"),
    ("truth", "cross_track_est_after_leg1_mean_abs_m", "Cross-track, estimated [m]"),
    ("truth", "cross_track_true_after_leg1_mean_abs_m", "Cross-track, true [m]"),
    ("truth", "altitude_err_est_after_leg1_mean_abs_m", "Altitude error, estimated [m]"),
    ("truth", "altitude_err_true_after_leg1_mean_abs_m", "Altitude error, true [m]"),
    ("truth", "est_error_horizontal_mean_m", "Horiz. estimation error [m]"),
    ("truth", "est_error_vertical_mean_abs_m", "Vert. estimation error [m]"),
]


def load(batch, suffix):
    p = os.path.join(ROOT, "results", batch + suffix)
    if not os.path.exists(p):
        return None
    with open(p) as fh:
        return json.load(fh)


def ms(d, k, nd=2):
    v = (d or {}).get(k)
    if not isinstance(v, dict) or v.get("mean") is None:
        return "–"
    s = v.get("std")
    return f"{v['mean']:.{nd}f} ± {s:.{nd}f}" if s is not None else f"{v['mean']:.{nd}f}"


def num(x, nd=2):
    return f"{x:.{nd}f}" if isinstance(x, (int, float)) and math.isfinite(x) else "–"


def main():
    out = sys.stdout
    missing = []
    for title, rows in BATCHES.items():
        out.write(f"\n### {title}\n\n")
        out.write("| Batch | Condition | Completed | " + " | ".join(h for _, _, h in COLS)
                  + " | Truth runs used | Worst time-fit residual [m] |\n")
        out.write("|" + "---|" * (len(COLS) + 5) + "\n")
        notes = []
        for b, cond in rows:
            src = {"agg": load(b, "_aggregate.json"), "truth": load(b, "_truth_aggregate.json")}
            a, t = src["agg"], src["truth"]
            if a is None:
                missing.append(b)
                out.write(f"| `{b}` | {cond} | not run |" + " |" * (len(COLS) + 2) + "\n")
                continue
            cells = [ms(src[s], k) for s, k, _ in COLS]
            used = f"{t.get('used')}/{t.get('runs')}" if t else "–"
            fit = num(t.get("time_fit_rms_m_worst")) if t else "–"
            out.write(f"| `{b}` | {cond} | {a.get('completed_runs')}/{a.get('requested_runs')} | "
                      + " | ".join(cells) + f" | {used} | {fit} |\n")
            # failed_runs = mission not completed; failures = run_batch exceptions (SITL did not start etc.)
            fails = set((t or {}).get("failed_runs") or []) | {str(f) for f in a.get("failures") or []}
            runs_csv = os.path.join(ROOT, "results", b + "_runs.csv")
            if os.path.exists(runs_csv):  # runs with no log at all are only in runs.csv (completed = 0)
                with open(runs_csv) as fh:
                    fails |= {r["run"] for r in csv.DictReader(fh) if r["completed"] in ("0", "False")}
            fails = sorted(fails)
            inv = (t or {}).get("truth_invalid_runs") or []
            if fails or inv:
                notes.append(f"- `{b}`: not completed {', '.join(fails) or 'none'}; "
                             f"ground truth invalid {', '.join(inv) or 'none'}")
        out.write("\nmean ± std over runs; '–' = not available. Cross-track and altitude errors are mean |·| after "
                  "the first leg (takeoff transient excluded); true values come from the PX4 ULog ground truth "
                  "(experiments/sils/groundtruth.py).\n")
        if notes:
            out.write("\n" + "\n".join(notes) + "\n")
    if missing:
        out.write(f"\nNot yet run: {', '.join(missing)}\n")


def update_doc(path=os.path.join(ROOT, "docs", "results.md")):
    """Replace the block between <!-- TABLES:BEGIN --> and <!-- TABLES:END --> in docs/results.md."""
    import io
    buf, real = io.StringIO(), sys.stdout
    sys.stdout = buf
    try:
        main()
    finally:
        sys.stdout = real
    with open(path) as fh:
        doc = fh.read()
    a, b = "<!-- TABLES:BEGIN -->", "<!-- TABLES:END -->"
    i, j = doc.index(a) + len(a), doc.index(b)
    with open(path, "w") as fh:
        fh.write(doc[:i] + "\n" + buf.getvalue().strip() + "\n" + doc[j:])
    print("updated", os.path.relpath(path, ROOT))


if __name__ == "__main__":
    if "--update-doc" in sys.argv:
        update_doc()
    else:
        main()
