#!/usr/bin/env python3
"""Fixed-wing offboard waypoint follower for PX4 v1.15 (ROS 2 Humble; --link dds | mavros as in the quadrotor node).

Differences from the quadrotor node (verified in PX4 v1.15.4 FixedwingPositionControl.cpp):
  * Takeoff uses PX4's takeoff mode (airframe rc_cessna has RWTO_TKOFF=1, MIS_TAKEOFF_ALT=30 m); offboard is
    engaged only once the aircraft is climbing.
  * Offboard position-only setpoint  -> FW_POSCTRL_MODE_AUTO  (pursuit toward the point; previous waypoint = own position).
  * Offboard position + velocity     -> FW_POSCTRL_MODE_AUTO_PATH (tracks the line through the point along the velocity
    direction). Scenario field "guidance": "path" (default) | "position".
  * Waypoints are fly-through (no hovering, no hold time); acceptance radius is tens of metres.
  * No landing: after the last waypoint RTL is commanded and the log is closed. Restart SITL before the next run.
Logged 'yaw'/'sp_yaw' = aircraft heading / leg bearing; xtrack = distance from the leg line.

Run via: env/run_in_container.sh fixedwing/offboard_waypoints_fw.py --scenario experiments/sils/scenarios/fw_rectangle.json
Requires: env/start_sitl.sh gz_rc_cessna running.
"""
import math

import px4_links as links
from quadrotor.offboard_waypoints import ARMED, NAV_OFFBOARD, QuadWaypointNode, main as base_main
from uav_common import geometry as geo

NAV_AUTO_TAKEOFF = 17


class FwWaypointNode(QuadWaypointNode):
    def __init__(self, scn, out_prefix, link=None):
        super().__init__(scn, out_prefix, link)
        self.guidance = scn.get("guidance", "path")
        self.airspeed = float(scn.get("cruise_speed_mps", 15.0))
        self.get_logger().info(f"fixed-wing guidance mode: {self.guidance}, cruise {self.airspeed} m/s")

    def _step(self):
        ph = self.phase
        if self.pos is None or self.status is None:
            if self._in_phase_s() > 30.0:
                self.get_logger().error("no PX4 data after 30 s; is SITL + MicroXRCEAgent running?")
                self._finish(False)
            return
        if self.status.arming_state == ARMED:
            self.was_armed = True
        now = self.now()

        if ph == "WAIT":
            if self.pos.xy_valid and self.pos.z_valid and self.ticks_in_phase > 20:
                self._set_phase("PREARM")

        elif ph == "PREARM":  # arm and request takeoff mode
            if self.status.arming_state == ARMED and self.status.nav_state == NAV_AUTO_TAKEOFF:
                self.start_xy = (self.pos.x, self.pos.y)
                self.start_z = self.pos.z
                self.wps = [(n, e, self.start_z - h) for n, e, h in self.wps_rel]
                self._set_phase("TAKEOFF")
            elif self._in_phase_s() > 30.0:
                self.get_logger().error("could not arm / enter takeoff mode within 30 s")
                self._finish(False)
            elif now - self.last_cmd_t > 1.0 and self.ticks_in_phase > 10:
                self.last_cmd_t = now
                self._cmd(links.CMD_COMPONENT_ARM_DISARM, 1)
                nan = math.nan  # NaN lat/lon/alt -> PX4 uses current position and MIS_TAKEOFF_ALT
                self._cmd(links.CMD_NAV_TAKEOFF, nan, 0.0,
                          param3=nan, param4=nan, param5=nan, param6=nan, param7=nan)

        elif ph == "TAKEOFF":  # wait for the runway takeoff + climb
            climbed = self.start_z - self.pos.z
            if climbed >= 0.8 * self.takeoff_alt:
                self._set_phase("ENGAGE")
            elif self._in_phase_s() > 180.0:
                self.get_logger().error(f"takeoff timeout (climbed {climbed:.1f} m)")
                self._finish(False)

        elif ph == "ENGAGE":  # switch to offboard while already streaming the first leg setpoint
            self._set_leg_setpoint(self.wps[0], (self.pos.x, self.pos.y))
            if self.status.nav_state == NAV_OFFBOARD:
                self.seg_start = (self.pos.x, self.pos.y)
                self.idx = 0
                self.wp_active_t = now
                self._set_phase("WAYPOINTS")
            elif self._in_phase_s() > 30.0:
                self.get_logger().error("could not enter offboard mode")
                self._finish(False)
            elif now - self.last_cmd_t > 1.0:
                self.last_cmd_t = now
                self._cmd(links.CMD_DO_SET_MODE, 1, 6)

        elif ph == "WAYPOINTS":
            wp = self.wps[self.idx]
            self._set_leg_setpoint(wp, self.seg_start)
            here = self._xyz()
            if geo.reached(here, wp, self.r_h, self.r_v):  # fly-through: no hold
                self.events.append({"wp_idx": self.idx, "t_active_s": self.wp_active_t,
                                    "t_reached_s": now, "pos_err_m": math.dist(here, wp)})
                self.get_logger().info(f"[{now:6.1f}s] waypoint {self.idx} reached")
                self.seg_start = (wp[0], wp[1])
                self.idx += 1
                self.wp_active_t = now
                if self.idx >= len(self.wps):
                    self.ok = True
                    self._set_phase("FINISH")
            elif now - self.wp_active_t > self.wp_timeout:
                self.get_logger().error(f"waypoint {self.idx} timeout")
                self.ok = False
                self._set_phase("FINISH")

        elif ph == "FINISH":
            self._cmd(links.CMD_NAV_RETURN_TO_LAUNCH)
            self._finish(self.ok)

    def _set_leg_setpoint(self, wp, leg_from):
        self.sp = wp
        brg = geo.bearing(leg_from, wp)
        self.sp_yaw = brg
        if self.guidance == "path":
            self.sp_vel = (self.airspeed * math.cos(brg), self.airspeed * math.sin(brg), 0.0)
        else:
            self.sp_vel = None


if __name__ == "__main__":
    base_main(FwWaypointNode, __doc__)
