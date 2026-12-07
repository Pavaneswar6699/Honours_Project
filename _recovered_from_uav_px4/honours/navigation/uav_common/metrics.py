"""Compute evaluation metrics from a run's CSV log + events JSON (stdlib only).

Usage (from the project root, host or container):
    PYTHONPATH=navigation python3 -m uav_common.metrics --csv logs/sils/RUN.csv --events logs/sils/RUN_events.json [--out summary.json]
"""
import argparse
import csv
import json
import math


def _f(v):
    return float(v) if v not in ("", None) else math.nan


def _stats(vals):
    vals = [v for v in vals if not math.isnan(v)]
    if not vals:
        return {"n": 0, "mean_abs": None, "rms": None, "max_abs": None}
    return {
        "n": len(vals),
        "mean_abs": sum(abs(v) for v in vals) / len(vals),
        "rms": math.sqrt(sum(v * v for v in vals) / len(vals)),
        "max_abs": max(abs(v) for v in vals),
    }


def summarize(csv_path: str, events_path: str) -> dict:
    with open(csv_path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    with open(events_path) as fh:
        ev = json.load(fh)

    wp_rows = [r for r in rows if r["phase"] == "WAYPOINTS"]
    n_wp = ev["n_waypoints"]
    reached = ev["events"]
    return {
        "scenario": ev["scenario"],
        "completed": ev["completed"],
        "waypoints_total": n_wp,
        "waypoints_reached": len(reached),
        "waypoint_completion_pct": 100.0 * len(reached) / n_wp if n_wp else None,
        "time_to_reach_s": [e["t_reached_s"] - e["t_active_s"] for e in reached],
        "final_pos_err_m": [e["pos_err_m"] for e in reached],
        "cross_track_m": _stats([_f(r["xtrack"]) for r in wp_rows]),
        "altitude_err_m": _stats([_f(r["alt_err"]) for r in wp_rows]),
        "heading_err_rad": _stats([_f(r["yaw_err"]) for r in wp_rows]),
        # waypoint-to-waypoint legs only (leg index >= 1): excludes the transition from takeoff onto the route
        "cross_track_after_leg1_m": _stats([_f(r["xtrack"]) for r in wp_rows if int(r["wp_idx"]) >= 1]),
        "altitude_err_after_leg1_m": _stats([_f(r["alt_err"]) for r in wp_rows if int(r["wp_idx"]) >= 1]),
        "max_abs_vz_mps": max((abs(_f(r["vz"])) for r in wp_rows), default=None),
        "log_rows": len(rows),
        "duration_s": _f(rows[-1]["t_s"]) if rows else None,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True)
    ap.add_argument("--events", required=True)
    ap.add_argument("--out")
    a = ap.parse_args()
    s = summarize(a.csv, a.events)
    text = json.dumps(s, indent=2)
    if a.out:
        with open(a.out, "w") as fh:
            fh.write(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
