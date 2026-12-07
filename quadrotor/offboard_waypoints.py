#!/usr/bin/env python3
"""Quadrotor offboard waypoint follower for PX4 (ROS 2 Humble).

Phases: WAIT -> PREARM (arm + offboard) -> TAKEOFF -> WAYPOINTS -> LAND -> DONE (or ABORT -> land).
Writes <out-dir>/<tag>.csv (20 Hz) and <tag>_events.json. Exit code 0 only if every waypoint was reached.

Link to PX4 (--link, see navigation/px4_links.py; the waypoint logic is identical for both):
  dds    (default) PX4 v1.15 uXRCE-DDS + px4_msgs release/1.15; needs MicroXRCEAgent on UDP 8888.
  mavros MAVROS in namespace /mavros (e.g. RflySim CopterSim in Mavlink_Full mode, or PX4 SITL's MAVLink port).

Run via:  env/run_in_container.sh quadrotor/offboard_waypoints.py --scenario experiments/sils/scenarios/quad_square.json
Requires: running PX4 SITL (env/start_sitl.sh gz_x500).
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

import px4_links as links
from uav_common import geometry as geo

NAV_OFFBOARD = 14
ARMED, DISARMED = 2, 1
CSV_COLS = ["t_s", "phase", "wp_idx", "x", "y", "z", "vx", "vy", "vz", "yaw",
            "sp_x", "sp_y", "sp_z", "sp_yaw", "pos_err", "xtrack", "alt_err", "yaw_err",
            "nav_state", "arming_state"]
DT = 0.05  # 20 Hz control/log loop
STALE_S = 2.0  # no position update for this long once data has flowed = PX4 / link died (seen 2026-12-06)


class QuadWaypointNode(Node):
    def __init__(self, scn, out_prefix, link=None):
        super().__init__("quad_waypoint_follower")
        self.scn = scn
        # waypoints given as [north, east, height_above_arming_point]; converted to local NED once armed
        self.wps_rel = [(float(n), float(e), float(h)) for n, e, h in scn["waypoints"]]
        self.wps = []
        self.start_z = 0.0
        self.r_h = scn["accept_radius_h_m"]
        self.r_v = scn["accept_radius_v_m"]
        self.hold_s = scn["hold_s"]
        self.wp_timeout = scn["wp_timeout_s"]
        self.takeoff_alt = float(scn["takeoff_alt_m"])
        self.takeoff_z = 0.0

        self.link = link or links.DdsLink()
        self.link.setup(self)  # creates the PX4 publishers/subscriptions; callbacks -> _on_pos / _on_status

        self.pos = None       # latest position (VehicleLocalPosition or the MAVROS equivalent, local NED)
        self.status = None    # latest status (arming_state, nav_state)
        self.phase = "WAIT"
        self.ok = False
        self.finished = False
        self.t0 = time.monotonic()
        self.phase_t0 = self.t0
        self.ticks_in_phase = 0
        self.last_cmd_t = -10.0
        self.idx = 0
        self.start_xy = (0.0, 0.0)
        self.seg_start = (0.0, 0.0)
        self.hold_since = None
        self.wp_active_t = 0.0
        self.events = []
        self.sp = (0.0, 0.0, 0.0)
        self.sp_yaw = 0.0
        self.sp_vel = None    # optional (vx, vy, vz); used by the fixed-wing path-following mode
        self.was_armed = False
        self.touch_since = None
        self.last_disarm_t = -1.0
        self.last_pos_t = None   # monotonic time of the last position message
        self.data_lost_s = None  # node time at which PX4 data went stale (None = never)
        self.landed = False      # quadrotor: disarmed after flight (fixed-wing never lands in a run)

        self.csv_path = out_prefix + ".csv"
        self.events_path = out_prefix + "_events.json"
        self._fh = open(self.csv_path, "w", newline="")
        self._w = csv.writer(self._fh)
        self._w.writerow(CSV_COLS)
        self.create_timer(DT, self._tick)
        self.get_logger().info(f"scenario '{scn['name']}': {len(self.wps_rel)} waypoints, link {self.link.name}, "
                               f"log -> {self.csv_path}")

    # ---------- helpers ----------
    def now(self):
        return time.monotonic() - self.t0

    def _on_pos(self, m):
        self.pos = m
        self.last_pos_t = time.monotonic()

    def _on_status(self, m):
        self.status = m

    def _set_phase(self, p):
        self.get_logger().info(f"[{self.now():6.1f}s] phase {self.phase} -> {p}")
        self.phase = p
        self.phase_t0 = time.monotonic()
        self.ticks_in_phase = 0
        self.hold_since = None

    def _in_phase_s(self):
        return time.monotonic() - self.phase_t0

    def _cmd(self, command, p1=0.0, p2=0.0, **extra):
        """Send a MAVLink/PX4 vehicle command. extra: param3..param7, e.g. param7=math.nan."""
        self.link.command(command, p1, p2, **extra)

    def _xyz(self):
        return (self.pos.x, self.pos.y, self.pos.z)

    # ---------- state machine ----------
    def _tick(self):
        if self.finished:
            return
        self.ticks_in_phase += 1
        # offboard heartbeat + setpoint must stream continuously
        self.link.heartbeat()

        # Stale-data watchdog (both vehicles): without it a dead PX4 leaves the last state frozen and the
        # node runs on to a phase timeout as if nothing happened. completed still means "all waypoints
        # reached"; the loss is recorded in the events JSON (px4_data_lost_s) so batches can flag the run.
        if self.last_pos_t is not None and time.monotonic() - self.last_pos_t > STALE_S:
            self.data_lost_s = self.now()
            self.get_logger().error(f"[{self.now():6.1f}s] no PX4 position update for {STALE_S:.0f} s in phase "
                                    f"{self.phase} (SITL or link died); ending run")
            self._finish(self.ok)
            return

        if self.pos is not None and self.phase == "WAIT":
            self.sp = (self.pos.x, self.pos.y, self.pos.z)
            self.sp_yaw = self.pos.heading

        self._step()
        if self.finished:
            return

        self.link.send_setpoint(self.sp, self.sp_vel, self.sp_yaw)
        self._log()

    def _step(self):
        ph = self.phase
        if self.pos is None or self.status is None:
            if self._in_phase_s() > 30.0:
                self.get_logger().error("no PX4 data after 30 s; is SITL + MicroXRCEAgent running?")
                self._finish(False)
            return
        if self.status.arming_state == ARMED:
            self.was_armed = True

        if ph == "WAIT":
            if self.pos.xy_valid and self.pos.z_valid and self.ticks_in_phase > 20:
                self._set_phase("PREARM")
        elif ph == "PREARM":
            self.sp = (self.pos.x, self.pos.y, self.pos.z)  # hold on the ground until armed
            armed = self.status.arming_state == ARMED
            offb = self.status.nav_state == NAV_OFFBOARD
            if armed and offb:
                self.start_xy = (self.pos.x, self.pos.y)
                self.start_z = self.pos.z  # ground reference: local z origin is NOT the ground
                self.takeoff_z = self.start_z - self.takeoff_alt
                self.wps = [(n, e, self.start_z - h) for n, e, h in self.wps_rel]
                self.sp_yaw = self.pos.heading
                self._set_phase("TAKEOFF")
            elif self._in_phase_s() > 30.0:
                self.get_logger().error("could not arm/enter offboard within 30 s")
                self._abort()
            elif self.now() - self.last_cmd_t > 1.0 and self.ticks_in_phase > 10:
                self.last_cmd_t = self.now()
                self._cmd(links.CMD_DO_SET_MODE, 1, 6)           # custom mode: offboard
                self._cmd(links.CMD_COMPONENT_ARM_DISARM, 1)     # arm
        elif ph == "TAKEOFF":
            self.sp = (self.start_xy[0], self.start_xy[1], self.takeoff_z)
            if abs(self.pos.z - self.takeoff_z) <= self.r_v and self._held():
                self.seg_start = self.start_xy
                self.idx = 0
                self.wp_active_t = self.now()
                self._set_phase("WAYPOINTS")
            elif self._in_phase_s() > 40.0:
                self.get_logger().error("takeoff timeout")
                self._abort()
        elif ph == "WAYPOINTS":
            wp = self.wps[self.idx]
            self.sp = wp
            here = self._xyz()
            if geo.dist_h(here, wp) > 2.0:
                self.sp_yaw = geo.bearing(here, wp)  # point the nose along the leg
            if geo.reached(here, wp, self.r_h, self.r_v):
                if self._held():
                    self.events.append({"wp_idx": self.idx, "t_active_s": self.wp_active_t,
                                        "t_reached_s": self.now(),
                                        "pos_err_m": math.dist(here, wp)})
                    self.get_logger().info(f"[{self.now():6.1f}s] waypoint {self.idx} reached")
                    self.seg_start = (wp[0], wp[1])
                    self.idx += 1
                    self.wp_active_t = self.now()
                    self.hold_since = None
                    if self.idx >= len(self.wps):
                        self.ok = True
                        self._set_phase("LAND")
                    return
            else:
                self.hold_since = None  # left the acceptance sphere: restart the hold timer
            if self.now() - self.wp_active_t > self.wp_timeout:
                self.get_logger().error(f"waypoint {self.idx} timeout")
                self._abort()
        elif ph == "LAND":
            if self.now() - self.last_cmd_t > 1.0 and self.status.nav_state != 18:  # 18 = AUTO_LAND
                self.last_cmd_t = self.now()
                self._cmd(links.CMD_NAV_LAND)
            # touchdown = back near the arming height and nearly still, held for 3 s
            down = abs(self.pos.z - self.start_z) < 0.5 and abs(self.pos.vz) < 0.3
            self.touch_since = (self.touch_since or time.monotonic()) if down else None
            touched = self.touch_since is not None and time.monotonic() - self.touch_since > 3.0
            if touched and self.status.arming_state == ARMED and self.now() - self.last_disarm_t > 1.0:
                first = self.last_disarm_t < 0
                self.last_disarm_t = self.now()
                if first:
                    self.get_logger().info(f"[{self.now():6.1f}s] touchdown detected (z/vz criterion); "
                                           "forcing disarm because PX4's land detector did not auto-disarm")
                self._cmd(links.CMD_COMPONENT_ARM_DISARM, 0, 21196)  # 21196 = force
            if self.was_armed and self.status.arming_state == DISARMED:
                self.landed = True
                self._finish(self.ok)
            elif self._in_phase_s() > 90.0:
                self.get_logger().error("landing not confirmed within 90 s")
                self._finish(self.ok)

    def _held(self):
        """True once the 'reached' condition has stayed true for hold_s (caller resets hold_since on exit)."""
        if self.hold_since is None:
            self.hold_since = time.monotonic()
        return time.monotonic() - self.hold_since >= self.hold_s

    def _abort(self):
        self.ok = False
        self._set_phase("LAND")

    # ---------- logging ----------
    def _log(self):
        if self.pos is None:
            return
        p = self.pos
        xt = alt = ""
        if self.phase == "WAYPOINTS" and self.idx < len(self.wps):
            wp = self.wps[self.idx]
            xt = f"{geo.cross_track((p.x, p.y), self.seg_start, (wp[0], wp[1])):.4f}"
            alt = f"{p.z - wp[2]:.4f}"
        self._w.writerow([f"{self.now():.3f}", self.phase, self.idx, f"{p.x:.4f}", f"{p.y:.4f}", f"{p.z:.4f}",
                          f"{p.vx:.4f}", f"{p.vy:.4f}", f"{p.vz:.4f}", f"{p.heading:.4f}",
                          f"{self.sp[0]:.4f}", f"{self.sp[1]:.4f}", f"{self.sp[2]:.4f}", f"{self.sp_yaw:.4f}",
                          f"{math.dist((p.x, p.y, p.z), self.sp):.4f}", xt, alt,
                          f"{geo.wrap_pi(self.sp_yaw - p.heading):.4f}",
                          "" if self.status is None else self.status.nav_state,
                          "" if self.status is None else self.status.arming_state])

    def _finish(self, ok):
        self.ok = ok
        self.finished = True
        self._fh.close()
        with open(self.events_path, "w") as fh:
            json.dump({"scenario": self.scn["name"], "completed": ok, "n_waypoints": len(self.wps_rel),
                       "landed": self.landed, "px4_data_lost_s": self.data_lost_s,
                       "events": self.events}, fh, indent=2)
        self.get_logger().info(f"finished, completed={ok}; wrote {self.csv_path}")


def main(node_cls=None, doc=None):
    node_cls = node_cls or QuadWaypointNode
    ap = argparse.ArgumentParser(description=doc or __doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--out-dir", default="logs/sils")
    ap.add_argument("--tag", default=None)
    ap.add_argument("--link", choices=["dds", "mavros"], default="dds",
                    help="dds: PX4 uXRCE-DDS (default); mavros: MAVROS in /mavros (e.g. RflySim)")
    args = ap.parse_args(remove_ros_args(sys.argv)[1:])

    with open(args.scenario) as fh:
        scn = json.load(fh)
    os.makedirs(args.out_dir, exist_ok=True)
    tag = args.tag or f"{scn['name']}_{time.strftime('%Y%m%d_%H%M%S')}"
    rclpy.init()
    node = node_cls(scn, os.path.join(args.out_dir, tag), link=links.make_link(args.link))
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().warning("interrupted; commanding land")
        node._cmd(links.CMD_NAV_LAND)
    ok = node.ok and node.finished
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
