"""Ground-truth evaluation of SILS runs from PX4's own flight log (ULog).

Why: the run CSVs written by the ROS 2 nodes contain PX4's *estimated* state, so every metric in
results/*_aggregate.json measures where the autopilot *thought* it was. In SITL, PX4's logger
always records the simulator's true state as well (src/modules/logger/logged_topics.cpp,
#ifdef CONFIG_ARCH_BOARD_PX4_SITL: vehicle_local_position_groundtruth etc.). SITL logs with
SDLOG_MODE=1 = "from boot until disarm" (src/modules/logger/params.c), so each SITL start writes one
.ulg covering boot -> first disarm (or -> SITL kill for fixed-wing, which never disarms). If PX4
disarms right after arming (e.g. a failsafe) and the node re-arms, the flight is NOT in the log;
such runs are flagged truth_valid = False.

Runs are also checked for PX4's own sensor TIMEOUT messages: those mean the simulation itself
stalled, so a failure in such a run is a simulator fault, not a navigation one.

What this does for one run (runNN.csv + runNN_events.json):
  1. find the .ulg written by the SITL instance that served the run (by wall-clock time),
  2. map CSV time (node wall clock) to ULog time (PX4/Gazebo sim clock): t_ulog = a*t_csv + c,
     fitted by matching the CSV's estimated positions to the ULog's vehicle_local_position;
     the fit residual also proves the right log was picked,
  3. put the true position into the estimator's frame using the 2 s on the ground before arming
     (offset = mean(estimate - truth) there); routes are defined relative to the arming point,
  4. recompute cross-track / altitude error from the TRUE position with the same leg geometry the
     node used, plus the estimation error (estimate - truth) and the true distance to each
     waypoint at the moment the node declared it reached.

Needs numpy + pyulog (host: the project .venv; see README).
    .venv/bin/python experiments/sils/groundtruth.py --batch quad_wind0          # one batch
    .venv/bin/python experiments/sils/groundtruth.py --all                       # every batch in logs/sils
"""
import argparse
import csv
import glob
import json
import math
import os
import statistics
import sys
from datetime import datetime, timezone

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "navigation"))
from uav_common import geometry as geo  # noqa: E402

ULOG_ROOT = os.path.expanduser("~/px4_work/PX4-Autopilot/build/px4_sitl_default/rootfs/log")
ARMED = 2
TOPICS = ["vehicle_local_position", "vehicle_local_position_groundtruth", "vehicle_status"]


# ---------------------------------------------------------------- locating the log
def ulog_start_epoch(path):
    """SITL names logs <YYYY-MM-DD>/<HH_MM_SS>.ulg in UTC at log start."""
    day = os.path.basename(os.path.dirname(path))
    hms = os.path.splitext(os.path.basename(path))[0]
    return datetime.strptime(f"{day} {hms}", "%Y-%m-%d %H_%M_%S").replace(tzinfo=timezone.utc).timestamp()


GOOD_FIT_M = 0.5  # CSV-vs-ULog estimate mismatch above this = alignment (and so the truth metrics) not trusted
# Sensor TIMEOUT = PX4 stopped receiving simulated sensor data, i.e. the simulation stalled.
# NOT a fault: "[timesync] time jump detected" appears every ~20 s in every run because the Gazebo sim
# clock runs ~1 % slower than the wall clock the DDS agent uses (matches the fitted rate a ~ 0.99).
FAULT_PATTERNS = ("TIMEOUT",)
EVENT_PATTERNS = FAULT_PATTERNS + ("Failsafe activated", "Disarmed by", "termination")


def find_ulog(csv_path, rows, ulog_root=ULOG_ROOT):
    """Pick the log of the SITL instance that served this run: among logs that started up to 120 s
    before the node started (SITL boots first) and before the run ended, the one whose estimate best
    matches the CSV. Falls back to a 3 h window (the wall clock jumps if the laptop sleeps mid-run;
    the node's monotonic clock does not count the sleep)."""
    run_end = os.path.getmtime(csv_path)
    run_start = run_end - float(rows[-1]["t_s"])
    cands = sorted((ulog_start_epoch(p), p) for p in glob.glob(os.path.join(ulog_root, "*", "*.ulg")))
    best = (np.inf, None, None, None)
    for lo in (run_start - 120.0, run_end - 3 * 3600.0):
        for t, p in cands:
            if lo <= t <= run_end:
                try:
                    L = load_ulog(p)
                    fit = fit_time_map(rows, L)
                except (ValueError, KeyError, IndexError):
                    continue
                if best[1] is None or fit[2] < best[0]:  # inf fit (log closed early) still counts
                    best = (fit[2], p, L, fit)
        # a log that started in the run's own window is the run's log even if its fit is poor (e.g. PX4 disarmed
        # by failsafe and closed the log early); only search the 3 h window when the run window has no log at all
        if best[1] is not None:
            break
    if best[1] is None:
        raise FileNotFoundError(f"no ULog with an arming event matches {csv_path}")
    return best[1], run_start - ulog_start_epoch(best[1]), best[2], best[3]


# ---------------------------------------------------------------- loading
def load_ulog(path):
    from pyulog import ULog  # imported here so the pure functions are testable without pyulog
    u = ULog(path, TOPICS)
    d = {x.name: x.data for x in u.data_list if x.multi_id == 0}
    est, gt, st = d["vehicle_local_position"], d["vehicle_local_position_groundtruth"], d["vehicle_status"]
    sec = lambda a: a["timestamp"] / 1e6  # noqa: E731
    return {
        "est_t": sec(est), "est": np.c_[est["x"], est["y"], est["z"]],
        "xy_reset": est["xy_reset_counter"], "z_reset": est["z_reset_counter"],
        # local-frame origins (last sample: EKF2 sets its origin once GPS is accepted)
        "est_ref": (float(est["ref_lat"][-1]), float(est["ref_lon"][-1])),
        "gt_ref": (float(gt["ref_lat"][-1]), float(gt["ref_lon"][-1])),
        "gt_t": sec(gt), "gt": np.c_[gt["x"], gt["y"], gt["z"]],
        "st_t": sec(st), "arming": st["arming_state"],
        "msgs": [(m.timestamp / 1e6, m.message.strip()) for m in u.logged_messages
                 if any(k in m.message for k in EVENT_PATTERNS)],
    }


def frame_offset(L, arm_ulog):
    """Offset estimate-frame minus truth-frame (NED, m).
    Horizontal: from the two local-frame origins (ref_lat/ref_lon), so it does not depend on what the estimate
    did before arming. Checked against the old method (mean est - truth over the 2 s before arming) on Gazebo
    runs: agreement within 0.06 m. The old method failed in PX4 SIH, where EKF2 dead-reckons for ~30 s before
    accepting GPS, resets xy shortly before arming and is still converging at arming.
    Vertical: mean est - truth over the 2 s before arming, using only samples after the last height reset
    (falls back to the full window if there are fewer than 10). Origins missing -> horizontal from that window."""
    w = (L["est_t"] > arm_ulog - 2.0) & (L["est_t"] < arm_ulog)
    i_arm = min(np.searchsorted(L["est_t"], arm_ulog), len(L["est_t"]) - 1)
    wz = w & (L["z_reset"] == L["z_reset"][i_arm])
    wz = wz if wz.sum() >= 10 else w
    d = L["est"][wz] - interp3(L["gt_t"], L["est_t"][wz], L["gt"])
    off = d.mean(axis=0)
    (elat, elon), (glat, glon) = L.get("est_ref", (np.nan, np.nan)), L.get("gt_ref", (np.nan, np.nan))
    if np.isfinite([elat, elon, glat, glon]).all():
        R = 6371000.0
        off[0] = math.radians(glat - elat) * R
        off[1] = math.radians(glon - elon) * R * math.cos(math.radians(elat))
    return off


def interp3(t, tq, xyz):
    return np.c_[[np.interp(tq, t, xyz[:, i]) for i in range(3)]].T


# ---------------------------------------------------------------- time alignment
def fit_time_map(rows, L):
    """Fit t_ulog = a*t_csv + c by matching the CSV's estimated positions to the ULog's estimate."""
    arm_csv = next((float(r["t_s"]) for r in rows if r["arming_state"] == str(ARMED)), None)
    # match from 1 s before arming on: before that the estimate may be dead-reckoning without GPS (PX4 SIH: ~30 s,
    # metres per second of drift, then an xy reset), which makes the fit hypersensitive to the time offset.
    # Gazebo runs: identical fit with or without the pre-arm rows (checked on quad_wind0, fw_wind0, fw_mavros).
    rows = [r for r in rows if arm_csv is None or float(r["t_s"]) >= arm_csv - 1.0]
    t_csv = np.array([float(r["t_s"]) for r in rows])
    p_csv = np.array([[float(r["x"]), float(r["y"]), float(r["z"])] for r in rows])
    arm_idx = np.flatnonzero(L["arming"] == ARMED)
    if arm_csv is None or not len(arm_idx):
        raise ValueError("no arming found in CSV or ULog")
    arm_ulog = L["st_t"][arm_idx[0]]

    def cost(a, c):
        q = a * t_csv + c
        ok = (q >= L["est_t"][0]) & (q <= L["est_t"][-1])
        if ok.sum() < 0.8 * len(q):
            return np.inf
        d = interp3(L["est_t"], q[ok], L["est"]) - p_csv[ok]
        return float(np.sqrt(np.mean(np.sum(d * d, axis=1))))

    a, c = 1.0, arm_ulog - arm_csv
    tm = t_csv.mean()
    for half in (3.0, 0.3, 0.03):  # alternate: offset c, then rate a (pivoting about the mean CSV time)
        c = min((cost(a, cc), cc) for cc in c + np.linspace(-half, half, 61))[1]
        a_new = min((cost(aa, c - (aa - a) * tm), aa) for aa in a + np.linspace(-0.02, 0.02, 41))[1]
        c, a = c - (a_new - a) * tm, a_new
    c = min((cost(a, cc), cc) for cc in c + np.linspace(-0.01, 0.01, 21))[1]
    # joint (a, c) refinement around that point (pivot = mean CSV time): the alternating search above can stop in a
    # local minimum when a and c are coupled (fw_sih run04: 3.86 m residual, while 10 s windows each matched to
    # 0.06-0.19 m with offsets drifting smoothly -0.41 -> -0.22 s). The grid contains the current point, so the
    # residual can only decrease.
    best = (cost(a, c), a, c)
    for da in np.linspace(-0.006, 0.006, 25):
        for dc in np.linspace(-0.6, 0.6, 121):
            aa, cc = a + da, c + dc - da * tm
            k = cost(aa, cc)
            if k < best[0]:
                best = (k, aa, cc)
    _, a, c = best
    c = min((cost(a, cc), cc) for cc in c + np.linspace(-0.01, 0.01, 21))[1]
    return a, c, cost(a, c), arm_ulog


# ---------------------------------------------------------------- per-run evaluation
def _stats(v):
    v = [x for x in v if not math.isnan(x)]
    if not v:
        return {"n": 0, "mean_abs": None, "rms": None, "max_abs": None}
    return {"n": len(v), "mean_abs": sum(map(abs, v)) / len(v),
            "rms": math.sqrt(sum(x * x for x in v) / len(v)), "max_abs": max(map(abs, v))}


def leg_geometry(rows):
    """Per row: (leg start xy, waypoint xyz) during WAYPOINTS, else None - rebuilt as the nodes do it.
    waypoint = setpoint; leg start = previous waypoint, or for leg 0 the node's own reference point
    (quad: position at arming = first TAKEOFF row; fixed-wing: position on entering WAYPOINTS)."""
    is_fw = any(r["phase"] == "ENGAGE" for r in rows)
    ref = next((r for r in rows if r["phase"] == ("WAYPOINTS" if is_fw else "TAKEOFF")), None)
    leg0 = (float(ref["x"]), float(ref["y"])) if ref else (0.0, 0.0)
    wps, out = {}, []
    for r in rows:
        if r["phase"] != "WAYPOINTS":
            out.append(None)
            continue
        i = int(r["wp_idx"])
        wps[i] = (float(r["sp_x"]), float(r["sp_y"]), float(r["sp_z"]))
        start = leg0 if i == 0 else wps.get(i - 1, wps[i])[:2]
        out.append((start, wps[i]))
    return out


def evaluate_run(csv_path, events_path, ulog_path=None, write_csv=True):
    with open(csv_path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    with open(events_path) as fh:
        ev = json.load(fh)
    lag = None
    if ulog_path is None:
        ulog_path, lag, L, (a, c, fit_rms, arm_ulog) = find_ulog(csv_path, rows)
    else:
        L = load_ulog(ulog_path)
        a, c, fit_rms, arm_ulog = fit_time_map(rows, L)

    offset = frame_offset(L, arm_ulog)

    # stream timing: in every run checked, PX4's estimate at time t matches Gazebo's pose stamped
    # ~0.08-0.10 s LATER. An estimator cannot know the future, so this is a timestamp offset between
    # the two streams (cause not identified), not estimation error. Fit it per run over the waypoint
    # phase (horizontal, mean removed) and compensate; the uncompensated error is reported too.
    wp_t = [float(r["t_s"]) for r in rows if r["phase"] == "WAYPOINTS"]
    m_wp = ((L["est_t"] >= a * wp_t[0] + c) & (L["est_t"] <= a * wp_t[-1] + c)) if wp_t else np.zeros(0, bool)
    lag = 0.0
    if m_wp.sum() > 50:
        def h_rms(d):
            e = L["est"][m_wp][:, :2] - interp3(L["gt_t"], L["est_t"][m_wp] + d, L["gt"])[:, :2]
            e -= e.mean(axis=0)
            return float(np.sqrt(np.mean(np.sum(e * e, axis=1))))
        lag = min((h_rms(d), d) for d in np.arange(-0.3, 0.3001, 0.01))[1]

    def truth(tq, d=None):
        return interp3(L["gt_t"], tq + (lag if d is None else d), L["gt"]) + offset

    geom = leg_geometry(rows)
    P = truth(a * np.array([float(r["t_s"]) for r in rows]) + c)
    out_rows, xt_gt, alt_gt, xt_est, alt_est, wp_of = [], {}, {}, {}, {}, {}
    gt_end = L["gt_t"][-1]
    for r, g, p in zip(rows, geom, P):
        if g is None or a * float(r["t_s"]) + c > gt_end:  # no truth after the log ends
            continue
        (s, wp), i = g, int(r["wp_idx"])
        wp_of[i] = wp
        xg = geo.cross_track((p[0], p[1]), s, (wp[0], wp[1]))
        xe = geo.cross_track((float(r["x"]), float(r["y"])), s, (wp[0], wp[1]))
        ag = p[2] - wp[2]
        xt_gt.setdefault(i, []).append(xg)
        xt_est.setdefault(i, []).append(xe)
        alt_gt.setdefault(i, []).append(ag)
        alt_est.setdefault(i, []).append(float(r["z"]) - wp[2])
        out_rows.append([r["t_s"], i, f"{p[0]:.4f}", f"{p[1]:.4f}", f"{p[2]:.4f}", f"{xg:.4f}", f"{ag:.4f}",
                         r["xtrack"], r["alt_err"]])

    # estimation error over the WAYPOINTS phase, on the ULog's own timeline
    est_err = {"h": _stats([]), "z": _stats([]), "h_raw": _stats([])}
    resets = {"xy": 0, "z": 0}
    if m_wp.any():
        tt = L["est_t"][m_wp]
        e = L["est"][m_wp] - truth(tt)
        e0 = L["est"][m_wp] - truth(tt, 0.0)
        est_err = {"h": _stats(np.hypot(e[:, 0], e[:, 1]).tolist()), "z": _stats(e[:, 2].tolist()),
                   "h_raw": _stats(np.hypot(e0[:, 0], e0[:, 1]).tolist())}
        resets = {"xy": int(np.ptp(L["xy_reset"][m_wp])), "z": int(np.ptp(L["z_reset"][m_wp]))}

    # true distance to each waypoint at the moment the node declared it reached
    reach = []
    for e_ in ev["events"]:
        wp = wp_of.get(e_["wp_idx"])
        if wp is None:
            continue
        p = truth(np.array([a * e_["t_reached_s"] + c]))[0]
        reach.append({"wp_idx": e_["wp_idx"], "est_dist_m": e_["pos_err_m"],
                      "true_dist_h_m": math.hypot(p[0] - wp[0], p[1] - wp[1]), "true_dz_m": p[2] - wp[2]})

    def after1(d):
        return [v for i, vs in d.items() if i >= 1 for v in vs]

    n_wp_rows = sum(g is not None for g in geom)
    coverage = len(out_rows) / n_wp_rows if n_wp_rows else 0.0
    events = [(round(t - arm_ulog, 1), m) for t, m in L["msgs"] if t >= arm_ulog]
    sim_fault = any(k in m for _, m in events for k in FAULT_PATTERNS)
    summary = {
        "run": os.path.splitext(os.path.basename(csv_path))[0],
        "ulog": ulog_path, "ulog_started_s_before_node": lag,
        "time_map": {"a": a, "c_s": c, "fit_rms_m": fit_rms},
        "truth_coverage_of_waypoints": coverage,
        "truth_valid": bool(fit_rms <= GOOD_FIT_M and coverage >= 0.95),
        "sim_fault": sim_fault,
        "px4_events_after_arming_s": events,
        "frame_offset_est_minus_truth_m": offset.tolist(),
        "truth_stream_lag_s": lag,
        "estimator_resets_during_waypoints": resets,
        "completed": ev["completed"],
        "cross_track_true_m": _stats([v for vs in xt_gt.values() for v in vs]),
        "cross_track_true_after_leg1_m": _stats(after1(xt_gt)),
        "cross_track_est_after_leg1_m": _stats(after1(xt_est)),
        "altitude_err_true_after_leg1_m": _stats(after1(alt_gt)),
        "altitude_err_est_after_leg1_m": _stats(after1(alt_est)),
        "est_error_horizontal_m": est_err["h"],
        "est_error_horizontal_uncompensated_m": est_err["h_raw"],
        "est_error_vertical_m": est_err["z"],
        "reach_events": reach,
    }
    base = os.path.splitext(csv_path)[0]
    if write_csv:
        with open(base + "_truth.csv", "w", newline="") as fh:
            wr = csv.writer(fh)
            wr.writerow(["t_s", "wp_idx", "x_true", "y_true", "z_true", "xtrack_true", "alt_err_true",
                         "xtrack_est", "alt_err_est"])
            wr.writerows(out_rows)
    with open(base + "_truth.json", "w") as fh:
        json.dump(summary, fh, indent=2)
    return summary


# ---------------------------------------------------------------- batch aggregation
def _ms(vals):
    vals = [v for v in vals if v is not None]
    if not vals:
        return None
    return {"mean": statistics.fmean(vals), "std": statistics.stdev(vals) if len(vals) > 1 else 0.0,
            "min": min(vals), "max": max(vals), "n": len(vals)}


def _fmt(s, k, f="mean_abs"):
    v = s[k][f]
    return "  nan" if v is None else f"{v:.3f}"


def pair_ulogs(runs, ulog_dir):
    """HILS: map each run CSV to the board ULog (copied from the SD card into ulog_dir, any sub-folders) whose estimate
    matches the run best. The SD card also holds logs of setup reboots and of other runs, so pairing by file order is
    not safe; the time-map fit residual decides, and a log is used for at most one run."""
    logs = {}
    for p in sorted(glob.glob(os.path.join(ulog_dir, "**", "*.ulg"), recursive=True)):
        try:
            logs[p] = load_ulog(p)
        except Exception as e:  # noqa: BLE001  logs without the needed topics (e.g. aborted boots)
            print(f"  skip {os.path.relpath(p, ulog_dir)}: {type(e).__name__}")
    pairs, used = {}, set()
    for r in runs:
        with open(r, newline="") as fh:
            rows = list(csv.DictReader(fh))
        best = (np.inf, None)
        for p, L in logs.items():
            if p in used:
                continue
            try:
                fit = fit_time_map(rows, L)[2]
            except (ValueError, KeyError, IndexError):
                continue
            if best[1] is None or fit < best[0]:
                best = (fit, p)
        if best[1] is not None:
            pairs[r] = best[1]
            used.add(best[1])
            print(f"  {os.path.basename(r)} <- {os.path.relpath(best[1], ulog_dir)} (fit {best[0]:.3f} m)")
        else:
            print(f"  {os.path.basename(r)}: no matching ULog in {ulog_dir}")
    return pairs


def evaluate_batch(batch, log_dir=os.path.join(ROOT, "logs", "sils"), res_dir=os.path.join(ROOT, "results"),
                   ulog_dir=None):
    """ulog_dir: HILS - take each run's ULog from this folder (pair_ulogs) instead of the SITL log folder."""
    runs = sorted(glob.glob(os.path.join(log_dir, batch, "run[0-9][0-9].csv")))
    ulog_for = pair_ulogs(runs, ulog_dir) if ulog_dir else {}
    out = []
    for p in runs:
        try:
            if ulog_dir and p not in ulog_for:
                raise FileNotFoundError("no paired ULog")
            s = evaluate_run(p, p[:-4] + "_events.json", ulog_for.get(p))
        except Exception as e:  # report and continue: one bad log must not hide the rest
            print(f"  {batch}/{os.path.basename(p)}: FAILED {type(e).__name__}: {e}")
            continue
        out.append(s)
        flags = ("" if s["truth_valid"] else " TRUTH-INVALID") + (" SIM-FAULT" if s["sim_fault"] else "")
        print(f"  {s['run']}: {os.path.basename(os.path.dirname(s['ulog']))}/{os.path.basename(s['ulog'])}"
              f" fit {s['time_map']['fit_rms_m']:.3f} m a={s['time_map']['a']:.4f}"
              f" cov {s['truth_coverage_of_waypoints']:.2f} ok={s['completed']}{flags} |"
              f" xtrack>1 est {_fmt(s, 'cross_track_est_after_leg1_m')} true {_fmt(s, 'cross_track_true_after_leg1_m')}"
              f" | alt>1 true {_fmt(s, 'altitude_err_true_after_leg1_m')}"
              f" (max {_fmt(s, 'altitude_err_true_after_leg1_m', 'max_abs')})"
              f" | est err h {_fmt(s, 'est_error_horizontal_m')} (max {_fmt(s, 'est_error_horizontal_m', 'max_abs')})"
              f" z {_fmt(s, 'est_error_vertical_m')} (max {_fmt(s, 'est_error_vertical_m', 'max_abs')})")
    done = [s for s in out if s["completed"] and s["truth_valid"]]

    def pick(k, f="mean_abs"):
        return [s[k][f] for s in done]

    agg = {
        "batch": batch, "runs": len(runs), "evaluated": len(out),
        "completed": sum(s["completed"] for s in out), "used": len(done),
        "truth_invalid_runs": [s["run"] for s in out if not s["truth_valid"]],
        "sim_fault_runs": [s["run"] for s in out if s["sim_fault"]],
        "failed_runs": [s["run"] for s in out if not s["completed"]],
        "note": "mean/std over runs that completed AND have valid truth ('used'); "
                "*_true from simulator ground truth, *_est from PX4's estimate",
        "cross_track_est_after_leg1_mean_abs_m": _ms(pick("cross_track_est_after_leg1_m")),
        "cross_track_true_after_leg1_mean_abs_m": _ms(pick("cross_track_true_after_leg1_m")),
        "cross_track_true_after_leg1_max_abs_m": _ms(pick("cross_track_true_after_leg1_m", "max_abs")),
        "altitude_err_est_after_leg1_mean_abs_m": _ms(pick("altitude_err_est_after_leg1_m")),
        "altitude_err_true_after_leg1_mean_abs_m": _ms(pick("altitude_err_true_after_leg1_m")),
        "altitude_err_true_after_leg1_max_abs_m": _ms(pick("altitude_err_true_after_leg1_m", "max_abs")),
        "est_error_horizontal_mean_m": _ms(pick("est_error_horizontal_m")),
        "est_error_horizontal_max_m": _ms(pick("est_error_horizontal_m", "max_abs")),
        "est_error_horizontal_uncompensated_mean_m": _ms(pick("est_error_horizontal_uncompensated_m")),
        "truth_stream_lag_s": _ms([s["truth_stream_lag_s"] for s in done]),
        "est_error_vertical_mean_abs_m": _ms(pick("est_error_vertical_m")),
        "est_error_vertical_max_abs_m": _ms(pick("est_error_vertical_m", "max_abs")),
        "reach_true_dist_h_max_m": _ms([max((e["true_dist_h_m"] for e in s["reach_events"]), default=None)
                                        for s in done]),
        "reach_true_dz_max_abs_m": _ms([max((abs(e["true_dz_m"]) for e in s["reach_events"]), default=None)
                                        for s in done]),
        "time_fit_rms_m_worst": max((s["time_map"]["fit_rms_m"] for s in out), default=None),
        "estimator_resets_any": any(s["estimator_resets_during_waypoints"]["xy"] or
                                    s["estimator_resets_during_waypoints"]["z"] for s in out),
    }
    os.makedirs(res_dir, exist_ok=True)
    with open(os.path.join(res_dir, f"{batch}_truth_aggregate.json"), "w") as fh:
        json.dump(agg, fh, indent=2)
    return agg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--batch", action="append", help="batch name under logs/sils (repeatable)")
    g.add_argument("--all", action="store_true", help="every batch directory in logs/sils with runNN.csv files")
    g.add_argument("--run", help="single run CSV (events JSON next to it)")
    ap.add_argument("--ulog", help="with --run: use this .ulg instead of searching")
    ap.add_argument("--log-kind", choices=["sils", "hils"], default="sils", help="logs/sils (default) or logs/hils")
    ap.add_argument("--ulog-dir", help="HILS: folder with the ULogs copied from the board's SD card")
    a = ap.parse_args()
    if a.run:
        print(json.dumps(evaluate_run(a.run, a.run[:-4] + "_events.json", a.ulog), indent=2))
        return
    log_dir = os.path.join(ROOT, "logs", a.log_kind)
    batches = a.batch or sorted(os.path.basename(os.path.dirname(p)) for p in
                                glob.glob(os.path.join(log_dir, "*", "run01.csv")))
    for b in batches:
        print(f"== {b}")
        agg = evaluate_batch(b, log_dir=log_dir, ulog_dir=a.ulog_dir)
        print(json.dumps({k: v for k, v in agg.items() if k != "note"}, indent=1))


if __name__ == "__main__":
    main()
