"""Transport layer between the waypoint nodes and PX4. The nodes' logic only sees:
  * node.pos    - object with x, y, z, vx, vy, vz (local NED, m, m/s), heading (rad, NED), xy_valid, z_valid
  * node.status - object with arming_state (1 disarmed, 2 armed) and nav_state (PX4 vehicle_status codes)
and calls link.heartbeat(), link.send_setpoint(...), link.command(...).

Two links:
  * "dds"    - PX4 uXRCE-DDS + px4_msgs (PX4 >= 1.14; our Ubuntu SITL). Identical to the original node code.
  * "mavros" - MAVROS over MAVLink (works with any recent PX4, including RflySim's CopterSim in Mavlink_Full
               mode, whose PX4 version is not stated in RflySim's docs). MAVROS uses ENU; converted here.

Command numbers are MAVLink MAV_CMD ids; px4_msgs' VehicleCommand constants use the same values, so a node's
_cmd(...) call means the same thing on both links (MAVROS sends it as COMMAND_LONG).
"""
import math
from types import SimpleNamespace

# MAVLink MAV_CMD ids (== px4_msgs VehicleCommand.VEHICLE_CMD_*)
CMD_NAV_RETURN_TO_LAUNCH = 20
CMD_NAV_LAND = 21
CMD_NAV_TAKEOFF = 22
CMD_DO_SET_MODE = 176
CMD_COMPONENT_ARM_DISARM = 400

# PX4 vehicle_status.nav_state codes, keyed by the PX4 mode names MAVROS reports
NAV_STATE_BY_MODE = {
    "MANUAL": 0, "ALTCTL": 1, "POSCTL": 2, "AUTO.MISSION": 3, "AUTO.LOITER": 4, "AUTO.RTL": 5,
    "ACRO": 10, "OFFBOARD": 14, "STABILIZED": 15, "AUTO.TAKEOFF": 17, "AUTO.LAND": 18,
    "AUTO.FOLLOW_TARGET": 19, "AUTO.PRECLAND": 20,
}


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def ned_to_enu(x, y, z):
    return y, x, -z


def enu_to_ned(e, n, u):
    return n, e, -u


def yaw_ned_to_enu(yaw):
    """NED heading (0 = north, clockwise) <-> ENU yaw (0 = east, counter-clockwise); the map is its own inverse."""
    return wrap_pi(math.pi / 2.0 - yaw)


yaw_enu_to_ned = yaw_ned_to_enu


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _qos():
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    pub = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
    sub = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
    return pub, sub


class DdsLink:
    """PX4 uXRCE-DDS (/fmu/in, /fmu/out). QoS as PX4's ROS 2 guide."""

    name = "dds"

    def setup(self, node):
        from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                                  VehicleLocalPosition, VehicleStatus)
        self._M = SimpleNamespace(mode=OffboardControlMode, sp=TrajectorySetpoint, cmd=VehicleCommand)
        self.node = node
        pub_qos, sub_qos = _qos()
        self.pub_mode = node.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", pub_qos)
        self.pub_sp = node.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", pub_qos)
        self.pub_cmd = node.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", pub_qos)
        node.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", node._on_pos, sub_qos)
        node.create_subscription(VehicleStatus, "/fmu/out/vehicle_status", node._on_status, sub_qos)

    def _us(self):
        return int(self.node.get_clock().now().nanoseconds / 1000)

    def heartbeat(self):
        m = self._M.mode()
        m.timestamp = self._us()
        m.position = True
        self.pub_mode.publish(m)

    def send_setpoint(self, pos, vel, yaw):
        sp = self._M.sp()
        sp.timestamp = self._us()
        sp.position = [float(v) for v in pos]
        sp.velocity = [float(v) for v in vel] if vel else [math.nan] * 3
        sp.acceleration = [math.nan] * 3
        sp.yaw = float(yaw)
        self.pub_sp.publish(sp)

    def command(self, command, p1=0.0, p2=0.0, **extra):
        m = self._M.cmd()
        m.timestamp = self._us()
        m.command = int(command)
        m.param1, m.param2 = float(p1), float(p2)
        for k, v in extra.items():
            setattr(m, k, float(v))
        m.target_system = m.source_system = 1
        m.target_component = m.source_component = 1
        m.from_external = True
        self.pub_cmd.publish(m)


class MavrosLink:
    """MAVROS 2 (ROS 2 Humble). Expects MAVROS running in namespace /mavros, connected to the vehicle.
    Position/velocity from /mavros/local_position/{pose,velocity_local} (ENU), state from /mavros/state.
    Setpoints go to /mavros/setpoint_raw/local (PositionTarget; MAVROS converts ENU -> NED for PX4). Streaming
    them at 20 Hz satisfies PX4's offboard heartbeat, so heartbeat() does nothing here."""

    name = "mavros"
    _IGN_VEL = 8 | 16 | 32          # PositionTarget.type_mask bits
    _IGN_ACC = 64 | 128 | 256
    _IGN_YAW_RATE = 2048

    def __init__(self, ns="/mavros"):
        self.ns = ns.rstrip("/")

    def setup(self, node):
        from geometry_msgs.msg import PoseStamped, TwistStamped
        from mavros_msgs.msg import PositionTarget, State
        from mavros_msgs.srv import CommandLong
        self._PT, self._CL = PositionTarget, CommandLong
        self.node = node
        self._pos = SimpleNamespace(x=0.0, y=0.0, z=0.0, vx=0.0, vy=0.0, vz=0.0, heading=0.0,
                                    xy_valid=False, z_valid=False)
        _, sub_qos = _qos()  # best-effort subscriber accepts reliable or best-effort publishers
        node.create_subscription(PoseStamped, f"{self.ns}/local_position/pose", self._on_pose, sub_qos)
        node.create_subscription(TwistStamped, f"{self.ns}/local_position/velocity_local", self._on_vel, sub_qos)
        node.create_subscription(State, f"{self.ns}/state", self._on_state, sub_qos)
        self.pub_sp = node.create_publisher(PositionTarget, f"{self.ns}/setpoint_raw/local", 10)  # reliable
        self.cli_cmd = node.create_client(CommandLong, f"{self.ns}/cmd/command")

    def _on_pose(self, m):
        p, q = m.pose.position, m.pose.orientation
        self._pos.x, self._pos.y, self._pos.z = enu_to_ned(p.x, p.y, p.z)
        self._pos.heading = yaw_enu_to_ned(yaw_from_quat(q.x, q.y, q.z, q.w))
        self._pos.xy_valid = self._pos.z_valid = True
        self.node._on_pos(self._pos)

    def _on_vel(self, m):
        v = m.twist.linear
        self._pos.vx, self._pos.vy, self._pos.vz = enu_to_ned(v.x, v.y, v.z)

    def _on_state(self, m):
        if not m.connected:
            return
        self.node._on_status(SimpleNamespace(arming_state=2 if m.armed else 1,
                                             nav_state=NAV_STATE_BY_MODE.get(m.mode, -1), mode=m.mode))

    def heartbeat(self):
        pass

    def send_setpoint(self, pos, vel, yaw):
        t = self._PT()
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.coordinate_frame = self._PT.FRAME_LOCAL_NED  # MAVROS: values in ENU, sent to PX4 as LOCAL_NED
        t.position.x, t.position.y, t.position.z = ned_to_enu(*[float(v) for v in pos])
        mask = self._IGN_ACC | self._IGN_YAW_RATE
        if vel:
            t.velocity.x, t.velocity.y, t.velocity.z = ned_to_enu(*[float(v) for v in vel])
        else:
            mask |= self._IGN_VEL
        t.type_mask = mask
        t.yaw = float(yaw_ned_to_enu(yaw))
        self.pub_sp.publish(t)

    def command(self, command, p1=0.0, p2=0.0, **extra):
        if not self.cli_cmd.service_is_ready():
            self.node.get_logger().warning(f"{self.ns}/cmd/command not available; command {command} not sent")
            return
        r = self._CL.Request()
        r.broadcast = False
        r.command = int(command)
        r.confirmation = 0
        r.param1, r.param2 = float(p1), float(p2)
        for k, v in extra.items():  # param3..param7
            setattr(r, k, float(v))
        self.cli_cmd.call_async(r)  # fire and forget like the DDS path; the node checks state instead


def make_link(name):
    if name == "dds":
        return DdsLink()
    if name == "mavros":
        return MavrosLink()
    raise ValueError(f"unknown link '{name}' (dds | mavros)")
