# System architecture

Verified against the PX4 v1.15.4 source tree in `~/px4_work/PX4-Autopilot` on 2026-12-06 unless marked
**[recommendation]** or **[unverified]**. Literature support: see `literature_review.md` / `references.md`.

## Components and responsibilities

| Component | Responsibility | Runs on |
|---|---|---|
| Waypoint nodes (`quadrotor/`, `fixedwing/`) | mission state machine, offboard setpoints, 20 Hz CSV log, events JSON | ROS 2 Humble, container |
| `navigation/uav_common` | geometry, metrics, credibility indices; no ROS, shared by both vehicles | anywhere |
| `navigation/px4_links.py` | transport: uXRCE-DDS (`/fmu/in`, `/fmu/out`, px4_msgs) or MAVROS (`/mavros/...`, ENU↔NED) | container |
| PX4 v1.15.4 | state estimation (EKF2), position/attitude control; MC and FW controllers differ | SITL process, or the flight controller in HILS |
| Vehicle dynamics + sensors | Gazebo gz-sim 7 (`x500`, `rc_cessna`), or PX4 SIH (`simulator_sih`) | container (SITL) / flight controller (SIH HILS) / RflySim CopterSim (Windows) |
| Micro XRCE-DDS Agent | bridges PX4's uORB DDS client to ROS 2 (UDP 8888 in SITL; serial/USB with hardware) | container |
| MAVROS 2.17 | MAVLink ↔ ROS 2 bridge; the route for RflySim and an alternative for HILS | container |
| Experiment tools | `run_batch.py` (fresh SITL per run, wind/noise/params), `groundtruth.py` (true state from ULog), plots | host |
| QGroundControl | optional: parameter setup and firmware flashing for HILS (v5.1.5 AppImage downloaded to `~/px4_work/hils_downloads/`, runs without install) | host |

## Why the quadrotor and fixed-wing paths differ (verified in PX4 v1.15.4)

| | Quadrotor (`gz_x500`, airframe 4001) | Fixed-wing (`gz_rc_cessna`, airframe 4003) |
|---|---|---|
| Takeoff | offboard position setpoint straight up | PX4 takeoff mode (runway takeoff), offboard engaged once climbing |
| Waypoint semantics | stop-and-hold, 0.5 m sphere, 1 s hold | fly-through, 30 m horizontal radius, no hold |
| Setpoint | position (+ yaw) | position + velocity → `FW_POSCTRL_MODE_AUTO_PATH` (line following); position only → pursuit |
| Constraints | none beyond thrust | minimum airspeed, bank/turn-radius limits; cannot hover or stop |
| End of mission | land + disarm | RTL; log closed (SITL restarted per run) |

## A. Quadrotor SILS (implemented, tested)

```mermaid
flowchart LR
  subgraph C["Docker container uav_px4 (Ubuntu 22.04, ROS 2 Humble)"]
    N["quad waypoint node<br/>(rclpy)"] -- "TrajectorySetpoint, OffboardControlMode,<br/>VehicleCommand  /fmu/in/*" --> A["MicroXRCEAgent<br/>UDP 8888"]
    A -- "VehicleLocalPosition, VehicleStatus<br/>/fmu/out/*" --> N
    A <-- "uXRCE-DDS (UDP)" --> P["PX4 v1.15.4 SITL<br/>EKF2 + MC position control"]
    P <-- "gz-transport: IMU, baro, mag, GPS,<br/>motor commands" --> G["Gazebo gz-sim 7<br/>x500 model, wind/noise worlds"]
  end
  N -- "CSV + events (docker cp)" --> H["Host: run_batch.py, groundtruth.py (ULog),<br/>plots, results/"]
  P -- "ULog incl. ground truth" --> H
```

## B. Fixed-wing SILS (implemented; tested before the data loss, re-test logged in PROGRESS.md)

Same transport as A; PX4 runs the fixed-wing controllers (TECS for speed/height, path-following lateral
guidance), Gazebo runs `rc_cessna` with an airspeed sensor. The node arms, requests PX4 takeoff mode, then
streams position+velocity setpoints along each leg.

```mermaid
flowchart LR
  N["fw waypoint node"] -- "/fmu/in/* (pos + vel along leg)" --> A["MicroXRCEAgent"] <--> P["PX4 SITL<br/>TECS + FW path following"]
  P -- "/fmu/out/*" --> A --> N
  P <-- "IMU, baro, airspeed, GPS / servo + throttle" --> G["Gazebo rc_cessna"]
```

## C. Quadrotor HILS **[recommendation; awaiting hardware]**

PX4 v1.15.4 ships `1100_rc_quad_x_sih.hil` (SIH: physics computed on the flight controller) and
`1001_rc_quad_x.hil` (classic HITL: external simulator sends `HIL_SENSOR`/`HIL_GPS`). Both Pixhawk 6C
(`px4_fmu-v6c`) and fmu-v5 boards have `CONFIG_MODULES_SIMULATION_SIMULATOR_SIH=y`. Classic HITL in PX4 v1.15
is limited to jMAVSim / Gazebo Classic ("PX4 supports HITL for multicopters (using jMAVSim or Gazebo Classic) and
VTOL (using Gazebo Classic)" [D2]), not the gz-sim used for SILS, so SIH [D3] is the
primary route.

```mermaid
flowchart LR
  subgraph FC["Pixhawk 6C / fmu-v5 board"]
    P["PX4 v1.15.4 firmware<br/>airframe 1100 (quad SIH)"] <--> S["simulator_sih<br/>(quad dynamics + sensors)"]
  end
  subgraph C["Container"]
    N["quad waypoint node"] <--> M["MAVROS  (or MicroXRCEAgent serial)"]
  end
  M <-- "MAVLink / uXRCE-DDS over USB serial" --> P
  P -- "ULog on SD card" --> H["Host analysis (same tools as SILS)"]
```

## D. Fixed-wing HILS **[recommendation; awaiting hardware]**

PX4 v1.15.4 has no classic-HITL fixed-wing airframe (only `1001` quad and `1002` VTOL), but has
`1101_rc_plane_sih.hil`. Same wiring as C with airframe 1101 and the fixed-wing node.

```mermaid
flowchart LR
  subgraph FC["Pixhawk board"]
    P["PX4 firmware, airframe 1101 (plane SIH)"] <--> S["simulator_sih (plane dynamics)"]
  end
  N["fw waypoint node (container)"] <--> M["MAVROS"] <-- "MAVLink over USB" --> P
```

## Controlled comparison design **[recommendation]**

SIH also exists as SITL (`make px4_sitl sihsim_quadx`, `sihsim_airplane`; airframes 10040/10041), so:

| Comparison | What differs | What it measures |
|---|---|---|
| SILS-Gazebo vs SILS-SIH | dynamics/sensor model | model sensitivity of the navigation metrics |
| SILS-SIH vs HILS-SIH | real MCU, real scheduling, serial link | hardware effect alone (same physics) |
| Quadrotor vs fixed-wing (each setting) | airframe + guidance | platform differences under one harness |

## RflySim (Windows) **[unverified details — see references]**

RflySim's CopterSim and RflySim3D are Windows applications; RflySim supports SIL and HIL with PX4 and exposes
MAVLink, which is why `px4_links.py` has a MAVROS path. Integration plan: RflySim on the Windows partition of
this laptop (or a second PC on the LAN) with the ROS 2 container on Ubuntu receiving MAVLink over UDP via
MAVROS. Exact ports/modes to be taken from the RflySim documentation when installing.
