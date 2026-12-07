#!/usr/bin/env python3
"""Agreement between two test setups (batches) with the Dai et al. (2019) credibility indices.

Usage (project root, host):
    python3 experiments/compare_batches.py --ref quad_wind0 --sim quad_sih          # one pair
    python3 experiments/compare_batches.py --pairs                                  # the standard SILS pairs
    python3 experiments/compare_batches.py --ref hils_quad --sim quad_sih           # HILS (reference) vs SILS-SIH
Writes results/compare_<ref>_vs_<sim>.json and prints a markdown table; --pairs --update-doc also replaces the
block between <!-- COMPARE:BEGIN --> and <!-- COMPARE:END --> in docs/results.md.

What is compared: per-run metrics of runs that completed and have valid ground truth (the same "used" runs as
groundtruth.py's aggregate), read from logs/{sils,hils}/<batch>/runNN_truth.json, and mission time from
results/<batch>_runs.csv. For each metric, the two batch means are scored with performance_index (eq. 3-5):
  * eta_5%     tolerance eps = 5 % of the reference mean (the paper's "usually applicable" Kp)
  * eta_spread tolerance from the reference's own run-to-run spread, Kp = max(5 %, 2*std/|mean|)
               (uav_common.credibility.kp_from_spread - a PROJECT CHOICE, stated as such)
  0.6 = pass mark (error equals the tolerance). Also reported: effect size d = (sim - ref) / pooled std, i.e. the
  difference in units of run-to-run variation (|d| < 1: within normal scatter). With n = 5 per batch these are
  descriptive figures, not significance tests.
The reference batch is the one closer to reality (HILS vs SILS; Gazebo vs SIH is a model-sensitivity check
with Gazebo as reference by convention only - neither model is validated against flight).
"""
import argparse
import csv
import json
import math
import os
import statistics
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "navigation"))
from uav_common import credibility as cred  # noqa: E402

LOG_ROOTS = [os.path.join(ROOT, "logs", "sils"), os.path.join(ROOT, "logs", "hils")]
METRICS = [  # (key, source, label)
    ("mission_time_s", "runs", "Mission time [s]"),
    ("cross_track_true_after_leg1_m", "truth", "True cross-track, mean |.| [m]"),
    ("altitude_err_true_after_leg1_m", "truth", "True altitude error, mean |.| [m]"),
    ("est_error_horizontal_m", "truth", "Horizontal estimation error [m]"),
    ("est_error_vertical_m", "truth", "Vertical estimation error, mean |.| [m]"),
]
PAIRS = [  # (ref, sim, what differs)
    ("fw_wind0", "fw_mavros", "link: uXRCE-DDS -> MAVROS (fixed-wing)"),
    ("quad_wind0", "quad_sih", "dynamics model: Gazebo x500 -> PX4 SIH (quadrotor)"),
    ("fw_wind0", "fw_sih", "dynamics model: Gazebo rc_cessna -> PX4 SIH (fixed-wing)"),
    ("quad_wind5E", "quad_wind5E_baro", "EKF2 height reference: GPS -> baro (quadrotor, wind 5 m/s)"),
    ("fw_wind0", "fw_inflight_wind0", "airspeed sensor used -> not used in flight (fixed-wing)"),
]


def batch_dir(batch):
    for r in LOG_ROOTS:
        d = os.path.join(r, batch)
        if os.path.isdir(d):
            return d
    raise FileNotFoundError(f"no logs for batch '{batch}' under logs/sils or logs/hils")


def load_batch(batch):
    """{'runs': n, 'completed': n, 'landed': n, 'landed_known': n, 'used': [run ids], metric_key: [values]}"""
    d = batch_dir(batch)
    runs = sorted(f[:-4] for f in os.listdir(d) if f.startswith("run") and f.endswith(".csv")
                  and "_truth" not in f)
    out = {"batch": batch, "runs": len(runs), "completed": 0, "landed": 0, "landed_known": 0, "used": []}
    # landing is only a test outcome for the quadrotor (fixed-wing missions end with RTL, never land)
    agg_p = os.path.join(ROOT, "results", batch + "_aggregate.json")
    fixed_wing = False
    if os.path.exists(agg_p):
        with open(agg_p) as fh:
            fixed_wing = "fw_" in os.path.basename(json.load(fh).get("conditions", {}).get("scenario", ""))
    mission = {}
    runs_csv = os.path.join(ROOT, "results", batch + "_runs.csv")
    if os.path.exists(runs_csv):
        with open(runs_csv) as fh:
            for r in csv.DictReader(fh):
                if r["completed"] in ("1", "True") and r["mission_time_s"] not in ("", "nan"):
                    mission[r["run"]] = float(r["mission_time_s"])
    vals = {k: [] for k, _, _ in METRICS}
    for run in runs:
        ev_p, tr_p = os.path.join(d, run + "_events.json"), os.path.join(d, run + "_truth.json")
        if os.path.exists(ev_p):
            with open(ev_p) as fh:
                ev = json.load(fh)
            out["completed"] += bool(ev.get("completed"))
            if ev.get("landed") is not None and not fixed_wing:
                out["landed_known"] += 1
                out["landed"] += bool(ev["landed"])
        if not os.path.exists(tr_p):
            continue
        with open(tr_p) as fh:
            tr = json.load(fh)
        if not (tr.get("completed") and tr.get("truth_valid")):
            continue
        out["used"].append(run)
        for k, src, _ in METRICS:
            v = mission.get(run) if src == "runs" else (tr.get(k) or {}).get("mean_abs")
            if v is not None and math.isfinite(v):
                vals[k].append(v)
    out.update(vals)
    return out


def compare_metric(ref, sim, coverage=2.0):
    """Scores for two samples of one metric. Pure function (tested in tests/test_sils_tools.py)."""
    if len(ref) < 1 or len(sim) < 1:
        return None
    mr, ms = statistics.fmean(ref), statistics.fmean(sim)
    sr = statistics.stdev(ref) if len(ref) > 1 else 0.0
    ss = statistics.stdev(sim) if len(sim) > 1 else 0.0
    kp = cred.kp_from_spread(ref, coverage=coverage)
    pooled = math.sqrt(((len(ref) - 1) * sr ** 2 + (len(sim) - 1) * ss ** 2) / max(1, len(ref) + len(sim) - 2))
    return {"ref_mean": mr, "ref_std": sr, "n_ref": len(ref), "sim_mean": ms, "sim_std": ss, "n_sim": len(sim),
            "diff": ms - mr, "rel_diff": (ms - mr) / mr if mr else None,
            "eta_5pct": cred.performance_index(mr, ms, kp=0.05),
            "kp_spread": kp, "eta_spread": cred.performance_index(mr, ms, kp=kp),
            "effect_size_d": (ms - mr) / pooled if pooled > 0 else None}


def compare(ref_batch, sim_batch, what=""):
    ref, sim = load_batch(ref_batch), load_batch(sim_batch)
    keys = ("runs", "completed", "landed", "landed_known", "used")
    res = {"ref": ref_batch, "sim": sim_batch, "what": what,
           "ref_runs": {k: ref[k] for k in keys}, "sim_runs": {k: sim[k] for k in keys}, "metrics": {}}
    for k, _, _ in METRICS:
        res["metrics"][k] = compare_metric(ref[k], sim[k])
    etas5 = [m["eta_5pct"] for m in res["metrics"].values() if m]
    etas = [m["eta_spread"] for m in res["metrics"].values() if m]
    res["combined_eta_5pct"], res["worst_eta_5pct"] = cred.combine(etas5), cred.worst(etas5)
    res["combined_eta_spread"], res["worst_eta_spread"] = cred.combine(etas), cred.worst(etas)
    with open(os.path.join(ROOT, "results", f"compare_{ref_batch}_vs_{sim_batch}.json"), "w") as fh:
        json.dump(res, fh, indent=2)
    return res


def fmt(x, nd=2):
    return "–" if x is None else f"{x:.{nd}f}"


def table(res):
    rr, sr = res["ref_runs"], res["sim_runs"]
    land = lambda r: f", landed {r['landed']}/{r['landed_known']}" if r["landed_known"] else ""  # noqa: E731
    lines = [f"**`{res['ref']}` (reference) vs `{res['sim']}`** — {res['what']}  ",
             f"completed {rr['completed']}/{rr['runs']}{land(rr)} vs {sr['completed']}/{sr['runs']}{land(sr)}; "
             f"runs used {len(rr['used'])} vs {len(sr['used'])}", "",
             "| Metric | Reference mean ± std | Compared mean ± std | Difference | Effect size d "
             "| η (5 %) | η (spread) |", "|---|---|---|---|---|---|---|"]
    for k, _, label in METRICS:
        m = res["metrics"][k]
        if not m:
            lines.append(f"| {label} | – | – | – | – | – | – |")
            continue
        rel = f" ({m['rel_diff'] * 100:+.0f} %)" if m["rel_diff"] is not None else ""
        lines.append(f"| {label} | {fmt(m['ref_mean'])} ± {fmt(m['ref_std'])} | {fmt(m['sim_mean'])} ± "
                     f"{fmt(m['sim_std'])} | {m['diff']:+.2f}{rel} | {fmt(m['effect_size_d'], 1)} "
                     f"| {fmt(m['eta_5pct'])} | {fmt(m['eta_spread'])} (Kp {m['kp_spread'] * 100:.0f} %) |")
    lines.append(f"| **combined (RMS) / worst** | | | | | {fmt(res['combined_eta_5pct'])} / "
                 f"{fmt(res['worst_eta_5pct'])} | {fmt(res['combined_eta_spread'])} / {fmt(res['worst_eta_spread'])} |")
    return "\n".join(lines)


def update_doc(text, path=os.path.join(ROOT, "docs", "results.md")):
    with open(path) as fh:
        doc = fh.read()
    a, b = "<!-- COMPARE:BEGIN -->", "<!-- COMPARE:END -->"
    i, j = doc.index(a) + len(a), doc.index(b)
    with open(path, "w") as fh:
        fh.write(doc[:i] + "\n" + text.strip() + "\n" + doc[j:])
    print("updated", os.path.relpath(path, ROOT), file=sys.stderr)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--ref")
    ap.add_argument("--sim")
    ap.add_argument("--what", default="")
    ap.add_argument("--pairs", action="store_true", help="the standard SILS comparisons (PAIRS)")
    ap.add_argument("--update-doc", action="store_true", help="with --pairs: write the tables into docs/results.md")
    a = ap.parse_args()
    if a.pairs:
        out = []
        for ref, sim, what in PAIRS:
            try:
                out.append(table(compare(ref, sim, what)))
            except FileNotFoundError as e:
                out.append(f"**`{ref}` vs `{sim}`**: not available ({e})")
        text = "\n\n".join(out)
        print(text)
        if a.update_doc:
            update_doc(text)
    elif a.ref and a.sim:
        print(table(compare(a.ref, a.sim, a.what)))
    else:
        ap.error("give --ref and --sim, or --pairs")


if __name__ == "__main__":
    main()
