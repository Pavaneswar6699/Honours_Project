#!/usr/bin/env python3
"""HILS batch: fly the SILS missions N times on the flight controller (PX4 SIH on the board) via MAVROS over USB.

Usage (host, project root; board flashed and set up with hils_board.py, container from env/start_hils_container.sh):
    python3 experiments/hils/run_hils.py --vehicle quadrotor -n 5 --name hils_quad
    python3 experiments/hils/run_hils.py --vehicle fixedwing -n 5 --name hils_fw
Test without a board (PX4 SITL SIH running in uav_px4, MAVLink over UDP):
    python3 experiments/hils/run_hils.py --vehicle quadrotor -n 1 --name test_hils_loop \
        --fcu udp://:14540@127.0.0.1:14580 --board-port udpin:0.0.0.0:14550 --no-reboot

Each run: reboot the board (fresh PX4 + SIH state + a new ULog, the equivalent of SILS's fresh SITL per run) ->
start MAVROS on the board's USB port -> run the unchanged mission node with --link mavros -> stop MAVROS.
Outputs, same format as SILS: logs/hils/<batch>/runNN.csv, runNN_events.json, runNN_stdout.txt,
results/<batch>_runs.csv and results/<batch>_aggregate.json.
Ground truth afterwards: copy the board's SD-card ULogs (one per run, in run order) to logs/hils/<batch>/ulog/ and run
groundtruth.py per run with --ulog (see docs/hils_plan.md).
"""
import argparse
import csv
import json
import os
import subprocess
import sys
import threading
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "experiments", "sils"))
sys.path.insert(0, os.path.join(ROOT, "navigation"))
import run_batch as rb  # noqa: E402  (row_from, aggregate, COLS: identical metrics to SILS)

RUN = os.path.join(ROOT, "env", "run_in_container.sh")
MAVROS_START = os.path.join(ROOT, "env", "start_mavros.sh")
MAVROS_LOG = os.path.expanduser("~/px4_work/mavros.log")
SCEN = {"quadrotor": "experiments/sils/scenarios/quad_square.json",
        "fixedwing": "experiments/sils/scenarios/fw_rectangle.json"}


def board(cont, args, timeout=180):
    """Run hils_board.py in the container; returns (rc, output)."""
    env = dict(os.environ, CONT=cont)
    p = subprocess.run([RUN, "experiments/hils/hils_board.py"] + args, cwd=ROOT, env=env, timeout=timeout,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    out = "\n".join(ln for ln in p.stdout.splitlines() if "multicast" not in ln and "no output directory" not in ln)
    return p.returncode, out


def board_port(cont):
    out = subprocess.run(["docker", "exec", cont, "bash", "-c",
                          "ls /dev/serial/by-id/* 2>/dev/null | head -1; ls /dev/ttyACM* 2>/dev/null | head -1"],
                         stdout=subprocess.PIPE, text=True).stdout.split()
    return out[0] if out else None


def start_mavros(cont, fcu, timeout=60):
    if os.path.exists(MAVROS_LOG):
        os.remove(MAVROS_LOG)
    env = dict(os.environ, CONT=cont, FCU_URL=fcu)
    proc = subprocess.Popen([MAVROS_START], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0 = time.time()
    while time.time() - t0 < timeout:
        if os.path.exists(MAVROS_LOG):
            with open(MAVROS_LOG, errors="ignore") as fh:
                if "Got HEARTBEAT, connected" in fh.read():
                    time.sleep(3)
                    return proc
        if proc.poll() is not None:
            raise RuntimeError("MAVROS exited early; see " + MAVROS_LOG)
        time.sleep(1)
    proc.kill()
    raise RuntimeError(f"MAVROS did not connect to {fcu} within {timeout} s; see {MAVROS_LOG}")


def stop_mavros(cont):
    subprocess.run(["docker", "exec", cont, "bash", "-c", "pkill -9 -f 'launch mavros'; pkill -9 -f lib/mavros/mavros_node; true"],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2)


def run_once(a, batch, i, fcu, bport):
    tag = f"run{i:02d}"
    out_dir = f"logs/hils/{batch}"
    lines = []
    if not a.no_reboot:
        rc, out = board(a.cont, ["reboot", "--port", bport])
        lines.append(f"[run_hils] board reboot rc={rc}\n{out}\n")
        if rc != 0:
            raise RuntimeError("board reboot failed:\n" + out)
    mproc = start_mavros(a.cont, fcu)
    try:
        script = rb.VEHICLES[a.vehicle][0]
        env = dict(os.environ, CONT=a.cont)
        node = subprocess.Popen([RUN, script, "--scenario", a.scenario or SCEN[a.vehicle], "--out-dir", out_dir,
                                 "--tag", tag, "--link", "mavros"], cwd=ROOT, env=env,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        watchdog = threading.Timer(900, node.kill)
        watchdog.start()
        for line in node.stdout:
            lines.append(line)
            print("   ", line.rstrip()[-150:], flush=True)
        rc = node.wait()
        watchdog.cancel()
    finally:
        mproc.kill()
        stop_mavros(a.cont)
    os.makedirs(os.path.join(ROOT, out_dir), exist_ok=True)
    with open(os.path.join(ROOT, out_dir, tag + "_stdout.txt"), "w") as fh:
        fh.writelines(lines)
    return tag, rc == 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--vehicle", choices=list(SCEN), required=True)
    ap.add_argument("-n", type=int, default=5)
    ap.add_argument("--name", required=True, help="batch name, e.g. hils_quad")
    ap.add_argument("--scenario", default=None)
    ap.add_argument("--cont", default="uav_hils", help="container with USB access (env/start_hils_container.sh)")
    ap.add_argument("--fcu", default=None, help="MAVROS fcu_url (default serial://<board>:921600)")
    ap.add_argument("--board-port", default=None, help="hils_board.py --port (default: the board's USB device)")
    ap.add_argument("--no-reboot", action="store_true", help="do not reboot between runs (testing against SITL)")
    a = ap.parse_args()

    bport = a.board_port or board_port(a.cont)
    if bport is None:
        sys.exit("no board found in container %s (plug it in; run env/start_hils_container.sh)" % a.cont)
    fcu = a.fcu or f"serial://{bport}:921600"
    print(f"HILS batch {a.name}: {a.vehicle}, n={a.n}, board {bport}, MAVROS {fcu}", flush=True)
    rc, out = board(a.cont, ["info", "--port", bport])
    print(out, flush=True)
    rows, failures = [], []
    for i in range(1, a.n + 1):
        print(f"=== {a.name}: run {i}/{a.n} ===", flush=True)
        try:
            tag, ok = run_once(a, a.name, i, fcu, bport)
            row = rb.row_from(tag, ok, a.name, log_kind="hils")
            if row is None:
                failures.append({"run": tag, "error": "no CSV/events written"})
                continue
            rows.append(row)
            print({k: row[k] for k in ("run", "completed", "waypoints_reached", "mission_time_s")}, flush=True)
        except Exception as e:  # keep going: a failed run is a result
            failures.append({"run": f"run{i:02d}", "error": str(e)[:500]})
            print(f"run {i} FAILED: {e}", flush=True)
    os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
    with open(os.path.join(ROOT, "results", a.name + "_runs.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=rb.COLS)
        w.writeheader()
        w.writerows(rows)
    agg = rb.aggregate(rows)
    agg.update({"batch": a.name, "requested_runs": a.n, "failures": failures,
                "conditions": {"scenario": a.scenario or SCEN[a.vehicle], "hils": True, "link": "mavros",
                               "fcu_url": fcu, "board_info": out[-2000:], "reboot_between_runs": not a.no_reboot}})
    with open(os.path.join(ROOT, "results", a.name + "_aggregate.json"), "w") as fh:
        json.dump(agg, fh, indent=2)
    print(f"done: {agg['completed_runs']}/{a.n} completed; results/{a.name}_aggregate.json", flush=True)


if __name__ == "__main__":
    main()
