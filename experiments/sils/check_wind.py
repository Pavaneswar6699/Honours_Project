#!/usr/bin/env python3
"""Check from PX4's ULogs whether simulated wind actually acts on the vehicle.

Quadrotor: to hold its route against a steady wind the vehicle must tilt its thrust vector into the wind, so the
mean horizontal (north, east) component of the thrust direction while airborne is ~0 in still air and points
upwind otherwise. Fixed-wing: groundspeed differs between legs flown with and against the wind.
Uses ground-truth attitude/velocity (vehicle_attitude_groundtruth, vehicle_local_position_groundtruth).

Usage (project root, host):  .venv/bin/python experiments/sils/check_wind.py quad_wind0 quad_wind5E
Reads logs/sils/<batch>/runNN_truth.json (written by groundtruth.py) to find each run's ULog.
"""
import glob
import json
import os
import sys

import numpy as np
from pyulog import ULog

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def thrust_dir_ned(q):
    """Unit thrust direction (body -z) in NED for quaternions q = [w, x, y, z] (PX4 convention), shape (n, 4)."""
    w, x, y, z = q.T
    # third column of the body->NED rotation matrix = body z axis in NED; thrust acts along -z_body
    zb = np.c_[2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)]
    return -zb


def analyse(ulog_path):
    u = ULog(ulog_path, ["vehicle_attitude_groundtruth", "vehicle_local_position_groundtruth"])
    d = {x.name: x.data for x in u.data_list if x.multi_id == 0}
    att, lp = d["vehicle_attitude_groundtruth"], d["vehicle_local_position_groundtruth"]
    q = np.c_[att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"]]
    t_att = att["timestamp"] / 1e6
    t_lp = lp["timestamp"] / 1e6
    z = lp["z"]
    airborne = t_lp[z < z[0] - 2.0]  # more than 2 m above the start height
    if len(airborne) < 10:
        return None
    t0, t1 = airborne[0], airborne[-1]
    m = (t_att >= t0) & (t_att <= t1)
    td = thrust_dir_ned(q[m])
    ml = (t_lp >= t0) & (t_lp <= t1)
    vn, ve = lp["vx"][ml], lp["vy"][ml]
    gs = np.hypot(vn, ve)
    course = np.arctan2(ve, vn)  # 0 = north, +pi/2 = east
    moving = gs > 3.0
    east = moving & (np.abs(course - np.pi / 2) < np.radians(20))
    west = moving & (np.abs(course + np.pi / 2) < np.radians(20))
    return {"thrust_north_mean": float(td[:, 0].mean()), "thrust_east_mean": float(td[:, 1].mean()),
            "tilt_mean_deg": float(np.degrees(np.arccos(np.clip(-td[:, 2], -1, 1))).mean()),
            "gs_eastbound_mps": float(gs[east].mean()) if east.any() else None,
            "gs_westbound_mps": float(gs[west].mean()) if west.any() else None,
            "airborne_s": float(t1 - t0)}


def main():
    for batch in sys.argv[1:]:
        print(f"== {batch}")
        for tj in sorted(glob.glob(os.path.join(ROOT, "logs", "sils", batch, "run*_truth.json"))):
            with open(tj) as fh:
                ulog = json.load(fh).get("ulog")
            r = analyse(ulog) if ulog and os.path.exists(ulog) else None
            print(f"  {os.path.basename(tj)[:5]}", {k: (round(v, 3) if isinstance(v, float) else v)
                                                   for k, v in (r or {"error": "no ulog/airborne data"}).items()})


if __name__ == "__main__":
    main()
