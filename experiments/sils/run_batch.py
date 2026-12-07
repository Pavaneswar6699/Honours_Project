#!/usr/bin/env python3
"""Repeat a SILS scenario N times with a fresh PX4 SITL for every run, then aggregate metrics.

Usage (project root, host; Docker container uav_px4 must exist):
  python3 experiments/sils/run_batch.py --vehicle quadrotor --scenario experiments/sils/scenarios/quad_square.json -n 5
  python3 experiments/sils/run_batch.py --vehicle fixedwing --scenario experiments/sils/scenarios/fw_rectangle.json -n 5

Outputs: logs/sils/<batch>/<tag>.csv|_events.json|_stdout.txt, results/<batch>_runs.csv, results/<batch>_aggregate.json,
         results/<batch>_overlay.png. A run counts as failed unless the node exits 0 (all waypoints reached).
"""
import argparse
import csv
import json
import os
import statistics
import subprocess
import sys
import threading
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "navigation"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # noise_models
from uav_common.metrics import summarize  # noqa: E402

CONT = "uav_px4"
START = os.path.join(ROOT, "env", "start_sitl.sh")
RUN = os.path.join(ROOT, "env", "run_in_container.sh")
MAVROS_START = os.path.join(ROOT, "env", "start_mavros.sh")
MAVROS_LOG = os.path.expanduser("~/px4_work/mavros.log")
# PX4 SITL target per simulator: Gazebo (gz) or PX4 SIH (same physics as SIH on the HILS board, airframes 10040/10041)
SIM_TARGETS = {"gz": {"quadrotor": "gz_x500", "fixedwing": "gz_rc_cessna"},
               "sih": {"quadrotor": "sihsim_quadx", "fixedwing": "sihsim_airplane"}}
# PX4 v1.15.4 airframe 10041_sihsim_airplane maps aileron/elevator/rudder/throttle to PWM_MAIN_FUNC3..6
# (actuator_outputs_sim indices 2..5), but simulator_sih (sih.cpp read_motors/generate_force_and_torques) reads
# surfaces from indices 0..2 and throttle from index 3 -> the elevator command drove thrust and the SIH state went NaN
# right after arming. The HIL airframe 1101 maps HIL_ACT_FUNC1..4 = 201,202,203,101 (indices 0..3); same here.
# With the remap alone the plane rolled over at ~9 m/s on the runway with the aileron saturated against the roll:
# 10041 sets CA_SV_CS0_TYPE 1 / CA_SV_CS0_TRQ_R -0.5, the HIL airframe 1101 sets TYPE 2 / TRQ_R +0.5 (opposite sign
# for the same SIH wing model) -> use the HIL airframe's aileron definition.
# Elevator: v1.15.4 sih.cpp feeds +u[1] to the tailplane, v1.16.0 feeds -pitch_cmd (sign fixed upstream); with
# CA_SV_CS1_TRQ_P +1 a nose-up command pitched the v1.15.4 model nose-down -> CA_SV_CS1_TRQ_P -1 here.
# The upstream v1.16.0 airframe makes the same mapping fix (PWM_MAIN_FUNC1..4) and aileron sign fix (TRQ_R +1).
SIH_FW_OUTPUT_FIX = {"PWM_MAIN_FUNC1": 201, "PWM_MAIN_FUNC2": 202, "PWM_MAIN_FUNC3": 203, "PWM_MAIN_FUNC4": 101,
                     "PWM_MAIN_FUNC5": 0, "PWM_MAIN_FUNC6": 0, "CA_SV_CS0_TYPE": 2, "CA_SV_CS0_TRQ_R": 0.5,
                     "CA_SV_CS1_TRQ_P": -1}
VEHICLES = {"quadrotor": ("quadrotor/offboard_waypoints.py", "gz_x500"),
            "fixedwing": ("fixedwing/offboard_waypoints_fw.py", "gz_rc_cessna")}
READY = "Startup script returned successfully"
PX4_DEFAULT_WORLD = os.path.expanduser("~/px4_work/PX4-Autopilot/Tools/simulation/gz/worlds/default.sdf")
CONT_WORLDS = "/root/honours_worlds"  # not wiped by run_in_container.sh


def prepare_world(wind_enu, batch):
    """Copy PX4's default world adding only <wind> (ENU m/s); put it in the project and the container."""
    with open(PX4_DEFAULT_WORLD) as fh:
        sdf = fh.read()
    if "<wind>" in sdf or sdf.count("</world>") != 1:
        raise RuntimeError("unexpected default.sdf structure; refusing to patch")
    e, n, u = wind_enu
    sdf = sdf.replace("</world>", f"    <wind>\n      <linear_velocity>{e} {n} {u}</linear_velocity>\n"
                                  f"    </wind>\n  </world>")
    local = os.path.join(ROOT, "experiments", "sils", "worlds", batch + ".sdf")
    os.makedirs(os.path.dirname(local), exist_ok=True)
    with open(local, "w") as fh:
        fh.write(sdf)
    subprocess.run(["docker", "exec", CONT, "mkdir", "-p", CONT_WORLDS], check=True)
    subprocess.run(["docker", "cp", local, f"{CONT}:{CONT_WORLDS}/"], check=True, stdout=subprocess.DEVNULL)
    return f"{CONT_WORLDS}/{batch}.sdf"


def set_params(params):
    for k, v in params.items():
        subprocess.run(["docker", "exec", CONT, "bash", "-c",
                        f"cd /root/px4_work/PX4-Autopilot/build/px4_sitl_default && ./bin/px4-param set {k} {v}"],
                       check=True, stdout=subprocess.DEVNULL)
COLS = ["run", "completed", "waypoints_reached", "mission_time_s", "xtrack_mean_m", "xtrack_rms_m",
        "xtrack_max_m", "alt_mean_m", "alt_max_m", "hdg_mean_rad", "duration_s",
        "xtrack_mean_after1_m", "xtrack_max_after1_m", "alt_mean_after1_m", "alt_max_after1_m", "px4_data_lost"]


def stop_sitl():
    subprocess.run(["docker", "exec", CONT, "bash", "-c",
                    "pkill -9 -x mavros_node; pkill -9 -x px4; pkill -9 -x MicroXRCEAgent; pkill -9 -x ruby; pkill -9 -x gz; "
                    "pkill -9 -x sleep; true"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2)


def start_sitl(target, world_file=None, models_dir=None, timeout=180):
    log = os.path.expanduser(f"~/px4_work/px4_sitl_{target}.log")
    if os.path.exists(log):
        os.remove(log)
    env = ["-e", f"WORLD_FILE={world_file}"] if world_file else []
    env += ["-e", f"MODELS_DIR={models_dir}"] if models_dir else []
    env += ["-e", "HEADLESS=0"] if os.environ.get("SITL_GUI") == "1" else []  # Gazebo window (flight videos)
    with open(START) as fh:
        proc = subprocess.Popen(["docker", "exec", "-i"] + env + [CONT, "bash", "-s", "--", target], stdin=fh,
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0 = time.time()
    while time.time() - t0 < timeout:
        if os.path.exists(log):
            with open(log, errors="ignore") as fh:
                if READY in fh.read():
                    time.sleep(5)  # let EKF / GPS settle
                    return proc
        if proc.poll() is not None:
            raise RuntimeError("SITL process exited early; see " + log)
        time.sleep(2)
    proc.kill()
    raise RuntimeError("SITL not ready within %d s; see %s" % (timeout, log))


def start_mavros(timeout=60):
    """MAVROS in the container, connected to PX4 SITL's MAVLink offboard port (for --link mavros)."""
    if os.path.exists(MAVROS_LOG):
        os.remove(MAVROS_LOG)
    with open(MAVROS_START) as fh:
        proc = subprocess.Popen(["docker", "exec", "-i", CONT, "bash", "-s"], stdin=fh,
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0 = time.time()
    while time.time() - t0 < timeout:
        if os.path.exists(MAVROS_LOG):
            with open(MAVROS_LOG, errors="ignore") as fh:
                if "Got HEARTBEAT, connected" in fh.read():
                    time.sleep(3)  # let plugins and services come up
                    return proc
        if proc.poll() is not None:
            raise RuntimeError("MAVROS exited early; see " + MAVROS_LOG)
        time.sleep(1)
    proc.kill()
    raise RuntimeError("MAVROS did not connect within %d s; see %s" % (timeout, MAVROS_LOG))


def run_once(vehicle, scenario, batch, i, world_file=None, params=None, inflight=None, models_dir=None, link="dds",
             sim="gz"):
    """inflight: params applied when the node logs 'TAKEOFF -> ENGAGE' (fixed-wing, after takeoff).
    link: 'dds' (uXRCE-DDS, default) or 'mavros' (MAVROS started in the container for this run)."""
    script = VEHICLES[vehicle][0]
    target = SIM_TARGETS[sim][vehicle]
    stop_sitl()
    proc = start_sitl(target, world_file, models_dir)
    mproc = None
    try:
        # set every run: SITL params persist on disk between runs of the same airframe
        p = {"NAV_DLL_ACT": 0, "FW_USE_AIRSPD": 1} if vehicle == "fixedwing" else {}  # 1 = airframe default
        if sim == "sih" and vehicle == "fixedwing":
            p.update(SIH_FW_OUTPUT_FIX)
        p.update(params or {})
        set_params(p)
        if link == "mavros":
            mproc = start_mavros()
        tag = f"run{i:02d}"
        out_dir = f"logs/sils/{batch}"
        node = subprocess.Popen([RUN, script, "--scenario", scenario, "--out-dir", out_dir, "--tag", tag,
                                 "--link", link],
                                cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        watchdog = threading.Timer(900, node.kill)
        watchdog.start()
        lines = []
        for line in node.stdout:
            lines.append(line)
            if inflight and "phase TAKEOFF -> ENGAGE" in line:
                set_params(inflight)
                lines.append(f"[run_batch] in-flight params set: {inflight}\n")
        rc = node.wait()
        watchdog.cancel()
        os.makedirs(os.path.join(ROOT, out_dir), exist_ok=True)
        with open(os.path.join(ROOT, out_dir, tag + "_stdout.txt"), "w") as fh:
            fh.writelines(lines)
        return tag, rc == 0
    finally:
        if mproc:
            mproc.kill()
        proc.kill()
        stop_sitl()


def row_from(tag, rc_ok, batch, log_kind="sils"):
    """log_kind: 'sils' (logs/sils/<batch>) or 'hils' (logs/hils/<batch>, experiments/hils/run_hils.py)."""
    base = os.path.join(ROOT, "logs", log_kind, batch, tag)
    if not (os.path.exists(base + ".csv") and os.path.exists(base + "_events.json")):
        return None
    s = summarize(base + ".csv", base + "_events.json")
    with open(base + "_events.json") as fh:
        ev_all = json.load(fh)
    ev = ev_all["events"]
    mt = (ev[-1]["t_reached_s"] - ev[0]["t_active_s"]) if ev else float("nan")
    return {"run": tag, "completed": int(bool(s["completed"] and rc_ok)),
            "waypoints_reached": s["waypoints_reached"], "mission_time_s": mt,
            "xtrack_mean_m": s["cross_track_m"]["mean_abs"], "xtrack_rms_m": s["cross_track_m"]["rms"],
            "xtrack_max_m": s["cross_track_m"]["max_abs"], "alt_mean_m": s["altitude_err_m"]["mean_abs"],
            "alt_max_m": s["altitude_err_m"]["max_abs"], "hdg_mean_rad": s["heading_err_rad"]["mean_abs"],
            "duration_s": s["duration_s"],
            "xtrack_mean_after1_m": s["cross_track_after_leg1_m"]["mean_abs"],
            "xtrack_max_after1_m": s["cross_track_after_leg1_m"]["max_abs"],
            "alt_mean_after1_m": s["altitude_err_after_leg1_m"]["mean_abs"],
            "alt_max_after1_m": s["altitude_err_after_leg1_m"]["max_abs"],
            # 1 = PX4 data stopped mid-run (node watchdog); field absent in logs from before 2026-12-07
            "px4_data_lost": int(ev_all.get("px4_data_lost_s") is not None)}


def aggregate(rows):
    agg = {"runs": len(rows), "completed_runs": sum(r["completed"] for r in rows)}
    for c in COLS[2:]:
        vals = [r[c] for r in rows if r[c] is not None and r[c] == r[c]]
        agg[c] = {"mean": statistics.fmean(vals) if vals else None,
                  "std": statistics.stdev(vals) if len(vals) > 1 else None,
                  "min": min(vals) if vals else None, "max": max(vals) if vals else None}
    return agg


def reaggregate(batch):
    """Rebuild results/<batch>_runs.csv and _aggregate.json from logs (keeps recorded conditions/failures)."""
    import glob
    agg_path = os.path.join(ROOT, "results", batch + "_aggregate.json")
    with open(agg_path) as fh:
        old = json.load(fh)
    rows = []
    for csv_path in sorted(glob.glob(os.path.join(ROOT, "logs", "sils", batch, "run*.csv"))):
        tag = os.path.basename(csv_path)[:-4]
        with open(csv_path[:-4] + "_events.json") as fh:
            done = json.load(fh)["completed"]
        rows.append(row_from(tag, done, batch))
    with open(os.path.join(ROOT, "results", batch + "_runs.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=COLS)
        w.writeheader()
        w.writerows(rows)
    agg = aggregate(rows)
    for k in ("batch", "requested_runs", "failures", "conditions"):
        if k in old:
            agg[k] = old[k]
    with open(agg_path, "w") as fh:
        json.dump(agg, fh, indent=2)
    print(f"reaggregated {batch}: {len(rows)} runs")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--vehicle", choices=VEHICLES, required=True)
    ap.add_argument("--scenario", required=True)
    ap.add_argument("-n", type=int, default=5)
    ap.add_argument("--name", help="batch name (default: <vehicle>_<timestamp>)")
    ap.add_argument("--wind", nargs=3, type=float, metavar=("E", "N", "U"),
                    help="constant wind, Gazebo ENU m/s; uses a copy of PX4's default world with only <wind> added")
    ap.add_argument("--param", action="append", default=[], metavar="NAME=VALUE",
                    help="PX4 parameter set after SITL start (runtime params only), repeatable")
    ap.add_argument("--no-airspeed-in-flight", action="store_true",
                    help="fixed-wing: keep FW_USE_AIRSPD=1 for takeoff, set 0 once offboard is being engaged "
                         "(SITL airspeed ignores wind, see docs)")
    ap.add_argument("--noise-scale", type=float,
                    help="multiply all Gazebo sensor-noise std devs of the vehicle model by this factor")
    ap.add_argument("--sim", choices=sorted(SIM_TARGETS), default="gz",
                    help="gz: Gazebo models (default); sih: PX4 SIH in SITL, the SILS baseline for SIH-based HILS")
    ap.add_argument("--link", choices=["dds", "mavros"], default="dds",
                    help="node-to-PX4 link: uXRCE-DDS (default) or MAVROS (the route RflySim uses)")
    ap.add_argument("--reaggregate", action="store_true",
                    help="recompute results of an existing batch (--name) from its logs; no flying")
    a = ap.parse_args()
    batch = a.name or f"{a.vehicle}_{time.strftime('%Y%m%d_%H%M%S')}"
    if a.reaggregate:
        return reaggregate(batch)
    params = dict(kv.split("=", 1) for kv in a.param)
    if a.sim == "sih" and (a.wind or a.noise_scale):
        ap.error("--wind / --noise-scale modify Gazebo worlds/models and cannot be used with --sim sih")
    inflight = {"FW_USE_AIRSPD": 0} if a.no_airspeed_in_flight else None
    subprocess.run(["docker", "start", CONT], stdout=subprocess.DEVNULL)
    wind = a.wind if a.wind else ([0.0, 0.0, 0.0] if a.noise_scale else None)  # custom models need our gz start
    world_file = prepare_world(wind, batch) if wind else None
    models_dir, n_noise = (None, 0)
    if a.noise_scale:
        from noise_models import prepare_models
        models_dir, n_noise = prepare_models(a.vehicle, a.noise_scale, batch, ROOT, CONT)
    conditions = {"scenario": a.scenario, "wind_enu_mps": wind, "px4_params": params,
                  "inflight_params": inflight, "noise_scale": a.noise_scale, "noise_values_scaled": n_noise,
                  "world": ("none (PX4 SIH internal dynamics)" if a.sim == "sih" else
                            "PX4 default.sdf + <wind>" if wind else "PX4 default (via make target)"),
                  "link": a.link, "sim": a.sim, "px4_target": SIM_TARGETS[a.sim][a.vehicle]}
    rows, failures = [], []
    for i in range(1, a.n + 1):
        print(f"=== {batch}: run {i}/{a.n} ===", flush=True)
        try:
            tag, rc_ok = run_once(a.vehicle, a.scenario, batch, i, world_file, params, inflight, models_dir, a.link,
                                   a.sim)
            row = row_from(tag, rc_ok, batch)
        except Exception as e:  # keep going: a failed run is a result too
            print("run failed:", e, flush=True)
            failures.append((i, str(e)))
            continue
        if row is None:
            failures.append((i, "no log produced"))
            continue
        rows.append(row)
        print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in row.items()}, flush=True)

    os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
    with open(os.path.join(ROOT, "results", batch + "_runs.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=COLS)
        w.writeheader()
        w.writerows(rows)
    agg = aggregate(rows) if rows else {}
    agg.update({"batch": batch, "requested_runs": a.n, "failures": failures, "conditions": conditions})
    with open(os.path.join(ROOT, "results", batch + "_aggregate.json"), "w") as fh:
        json.dump(agg, fh, indent=2)
    if rows:
        subprocess.run([sys.executable, os.path.join(ROOT, "visualisations", "plot_batch.py"), batch], cwd=ROOT)
        # ground-truth check from PX4's own logs (needs numpy + pyulog: the project .venv)
        venv_py = os.path.join(ROOT, ".venv", "bin", "python")
        if os.path.exists(venv_py):
            subprocess.run([venv_py, os.path.join(ROOT, "experiments", "sils", "groundtruth.py"), "--batch", batch],
                           cwd=ROOT)
        else:
            print("ground truth skipped: create .venv with pyulog (see README)", flush=True)
    print(json.dumps(agg, indent=2))
    sys.exit(0 if len(rows) == a.n and agg.get("completed_runs") == a.n else 1)


if __name__ == "__main__":
    main()
