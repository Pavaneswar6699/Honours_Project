#!/usr/bin/env python3
"""Put a borrowed flight controller back as it was: restore the ArduPilot parameters saved before PX4 was flashed.

Run inside the HILS container AFTER flashing the ArduPilot firmware back (hils_board.py flash <arducopter.apj>):
    CONT=uav_hils env/run_in_container.sh experiments/hils/restore_ardupilot.py \
        /root/px4_work/hils_downloads/ardupilot_backup/pixhawk1_ardupilot_params.csv

The backup CSV (NAME,value per line) was read from the board over MAVLink (PARAM_REQUEST_LIST) before PX4 was
flashed. PX4 overwrote the parameter storage, so ArduPilot starts from defaults; every saved value is written back
with PARAM_SET and read back. Passes are separated by a reboot, because some parameters only appear after an enabling
parameter is set and the board rebooted (e.g. BATT2_* after BATT2_MONITOR). Read-only/statistics parameters
(STAT_*, FORMAT_VERSION, ...) are reported but not counted as failures.
"""
import glob
import sys
import time

from pymavlink import mavutil

READ_ONLY_PREFIXES = ("STAT_", "FORMAT_VERSION", "SYSID_SW_")


def find_port():
    c = sorted(glob.glob("/dev/serial/by-id/*")) + sorted(glob.glob("/dev/ttyACM*"))
    return c[0] if c else None


def connect(timeout=90):
    t0 = time.time()
    while time.time() - t0 < timeout:
        p = find_port()
        if p:
            try:
                m = mavutil.mavlink_connection(p, baud=115200)
                if m.wait_heartbeat(timeout=10):
                    return m, p
                m.close()
            except Exception:
                pass
        time.sleep(2)
    sys.exit("no MAVLink heartbeat from the board")


def fetch_all(m, timeout=60):
    m.mav.param_request_list_send(m.target_system, m.target_component)
    params, total, t0 = {}, None, time.time()
    while time.time() - t0 < timeout:
        p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
        if p is None:
            if total and len(params) >= total:
                break
            continue
        params[p.param_id] = (p.param_value, p.param_type)
        total = p.param_count
        if len(params) >= total:
            break
    return params


def close_enough(a, b):
    return abs(a - b) <= 1e-4 * max(1.0, abs(b))


def set_param(m, name, value, ptype):
    for _ in range(3):
        m.mav.param_set_send(m.target_system, m.target_component, name.encode(), float(value), ptype)
        t0 = time.time()
        while time.time() - t0 < 1.5:
            r = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if r is not None and r.param_id == name:
                if close_enough(r.param_value, value):
                    return True
                break
    return False


def reboot(m):
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
    time.sleep(1)
    try:
        m.close()
    except Exception:
        pass
    time.sleep(10)


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    saved = {}
    for ln in open(sys.argv[1]):
        if "," in ln:
            k, v = ln.strip().split(",", 1)
            saved[k] = float(v)
    print(f"{len(saved)} saved parameters")
    pending = dict(saved)
    for npass in range(1, 4):
        m, port = connect()
        hb = m.messages.get("HEARTBEAT")
        if hb is not None and hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
            sys.exit(f"board on {port} is not running ArduPilot (autopilot={hb.autopilot}); flash it first")
        cur = fetch_all(m)
        todo = {k: v for k, v in pending.items() if k in cur and not close_enough(cur[k][0], v)}
        missing = [k for k in pending if k not in cur]
        print(f"pass {npass} on {port}: {len(cur)} params on board, {len(todo)} to change, "
              f"{len(missing)} not present yet", flush=True)
        failed = [k for k, v in todo.items() if not set_param(m, k, v, cur[k][1])]
        pending = {k: saved[k] for k in failed + missing}
        if not todo and not missing:
            m.close()
            break
        reboot(m)  # also makes newly enabled parameter groups appear
    m, port = connect()
    cur = fetch_all(m)
    m.close()
    diff = {k: (v, cur[k][0] if k in cur else None) for k, v in saved.items()
            if k not in cur or not close_enough(cur[k][0], v)}
    ro = {k for k in diff if k.startswith(READ_ONLY_PREFIXES)}
    bad = {k: d for k, d in diff.items() if k not in ro}
    print(f"final: {len(saved) - len(diff)}/{len(saved)} parameters match the backup; "
          f"{len(ro)} read-only/statistics differ (expected)")
    for k, (want, got) in sorted(bad.items()):
        print(f"  DIFFERS {k}: saved {want}, board {got}")
    print("RESTORED" if not bad else "restore incomplete: see DIFFERS lines")


if __name__ == "__main__":
    main()
