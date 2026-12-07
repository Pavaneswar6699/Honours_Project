# SILS methodology

Everything here describes code in this repository and facts checked in the PX4 v1.15.4 source tree
(`~/px4_work/PX4-Autopilot`, paths below are relative to it). Literature behind the choices: `literature_review.md`.

## 1. Test harness

- **One run = fresh simulator.** `experiments/sils/run_batch.py` kills PX4, Gazebo, the DDS agent and MAVROS,
  starts a new SITL (`env/start_sitl.sh`), waits for PX4's "Startup script returned successfully" plus 5 s for
  EKF2 to settle, sets parameters, runs the node (`env/run_in_container.sh`) and stops everything again.
  No state carries over between runs except PX4's parameter file, so the parameters the test relies on are set
  explicitly every run (`NAV_DLL_ACT=0`, `FW_USE_AIRSPD`).
- **Batch = N runs of one condition** (N = 5). A run counts as completed only if the node exits 0 = every
  waypoint was reached within its timeout. Failed runs stay in the batch (`failures`) — they are results.
- **Watchdog.** If PX4's position stream stops for 2 s, the node ends the run and records `px4_data_lost_s`
  (added 2026-12-07 after one SITL run froze mid-landing; see PROGRESS.md).
- The full campaign is `experiments/sils/run_campaign.sh`.

## 2. Vehicles and scenarios (`experiments/sils/scenarios/`)

| | Quadrotor `quad_square.json` | Fixed-wing `fw_rectangle.json` |
|---|---|---|
| PX4 airframe | 4001 `gz_x500` | 4003 `gz_rc_cessna` |
| Route | 10 m square at 5 m height | 300 m × 200 m rectangle at 40 m |
| Takeoff | offboard climb to 5 m | PX4 takeoff mode (runway), climb to 30 m, then offboard |
| Acceptance | 0.5 m horizontal and vertical, held 1 s | 30 m horizontal / 10 m vertical, fly-through |
| Guidance | position setpoint at the waypoint | position + velocity along the leg (PX4 FW path following, `FW_POSCTRL_MODE_AUTO_PATH`); `fw_rectangle_pursuit.json` = position only (pursuit) |
| Speed | PX4 MPC defaults | 15 m/s cruise |
| End | land, disarm | RTL commanded, log closed |

Waypoints are given relative to the arming point (north, east, height) and converted to PX4's local NED frame
once the vehicle is armed, because the local origin is not the ground.

## 3. Conditions

| Condition | How | Notes |
|---|---|---|
| Nominal | PX4 `default.sdf` world | — |
| Wind 5 m/s blowing east | copy of `Tools/simulation/gz/worlds/default.sdf` with only `<wind><linear_velocity>5 0 0</linear_velocity></wind>` (Gazebo ENU) added | constant, no gusts. The world loads no `WindEffects` system and the models do not set `enable_wind`, so whether wind acts had to be checked empirically: see §3.1 |
| Sensor noise × 10 | every `<stddev>` / `<dynamic_bias_stddev>` in the model's `model.sdf` multiplied by 10 (copy, PX4's files untouched) | affects **IMU (12 values) + barometer (1)** only. GPS and magnetometer come from PX4's own simulators (`SENS_EN_GPSSIM=1`, `SENS_EN_MAGSIM=1` in airframes 4001/4003); the rc_cessna Gazebo airspeed sensor is scaled too but not used (below) |
| Link: MAVROS instead of uXRCE-DDS | `--link mavros` (MAVROS 2.17, namespace `mavros`) | the route RflySim and the HILS board use; same node logic (`navigation/px4_links.py`) |
| Dynamics model: PX4 SIH instead of Gazebo | `--sim sih` → `make px4_sitl sihsim_quadx` (airframe 10040) / `sihsim_airplane` (10041) | the same `simulator_sih` code that runs on the flight controller in SIH HILS, so SILS-SIH is the baseline for HILS-SIH. No world: wind/noise options are rejected. Fixed-wing SIH does not fly in v1.15.4 (see `results.md` §4) |

### 3.1 Does the wind act? (`experiments/sils/check_wind.py`)
To hold a route against a steady wind a multicopter must tilt its thrust vector upwind. From ground-truth
attitude in the ULog, the mean east component of the thrust direction while airborne was 0.000 ± 0.001 in all
five `quad_wind0` runs and −0.06 (≈ 3.4° tilted west, i.e. into a wind blowing east) in the wind + noise run
`dbg_quad_wind_noise` → the world wind does act on the x500. Five-run confirmation (2026-12-07): east component
−0.058 to −0.059 in all four flown `quad_wind5E` runs, 0.000 to −0.001 in all five `quad_wind0` runs; mean tilt
13.3–14.0° vs 11.2–12.0°. Quadrotor groundspeeds on east/west legs are unchanged (≈ 5.0–5.2 m/s both ways) because
the position controller holds the commanded speed.
Fixed-wing: groundspeed on east- vs west-bound legs is asymmetric even without wind (`fw_wind0`: 12.5–12.7 vs
15.3–15.5 m/s — leg order and climb after takeoff, not wind), so the wind effect is read against the control batch
`fw_inflight_wind0` (same airspeed-off setting, no wind): see `results.md`.

### 3.2 Fixed-wing airspeed in wind
In PX4 v1.15.4 SITL the airspeed of `rc_cessna` comes from `sensor_airspeed_sim` (`SENS_EN_ARSPDSIM=1`), which
computes it from the *ground* velocity of `vehicle_local_position_groundtruth` rotated into the body frame,
with no wind term (`src/modules/simulation/sensor_airspeed_sim/SensorAirspeedSim.cpp`, lines 122–139); the
Gazebo airspeed subscription is compiled out (`#if 0` in `src/modules/simulation/gz_bridge/GZBridge.cpp`).
With 5 m/s wind the simulated airspeed is wrong by up to 5 m/s and TECS would regulate the wrong quantity.
The fixed-wing wind and noise batches therefore use `--no-airspeed-in-flight`: `FW_USE_AIRSPD=1` for takeoff,
`0` once the node engages offboard (TECS then runs without airspeed). Batches `fw_inflight_*` use this;
`fw_wind0` is the airspeed-on reference. This is a SITL limitation to state in the thesis, not a property of
the aircraft.

## 4. Metrics (`navigation/uav_common/metrics.py`, `experiments/sils/groundtruth.py`)

Logged at 20 Hz by the node (PX4's *estimate*), and recomputed from the simulator's *true* state in PX4's ULog
(`vehicle_local_position_groundtruth`, logged in SITL builds):

| Metric | Definition |
|---|---|
| Waypoint completion | reached / total; run completed only if all reached |
| Mission time | first waypoint activation → last waypoint reached |
| Cross-track error | signed distance from the current leg line (leg start = previous waypoint; leg 0 starts at the arming point (quad) or the offboard engage point (fixed-wing)); mean |·|, RMS, max |
| "after leg 1" variants | the same, excluding leg 0 (the transition from takeoff onto the route) |
| Altitude error | z − waypoint z during the waypoint phase |
| Heading error | commanded yaw / leg bearing − vehicle heading |
| Estimation error | PX4 estimate − truth (horizontal, vertical) |

**Time alignment for ground truth.** CSV time (node wall clock) is mapped to ULog time (simulation clock) with
`t_ulog = a·t_csv + c`, fitted by matching the CSV's estimated positions to the ULog's estimate from 1 s before
arming onwards (alternating search on c and a, then a joint 2-D refinement); the fit residual (0.01–0.13 m over
Gazebo DDS runs, ≤ 0.30 m in SIH) shows the right log was paired, and a run whose
residual exceeds 0.5 m is excluded from the true-state metrics (`truth_valid = False`). The Gazebo clock runs ≈ 1 %
slower than wall time (fitted a ≈ 0.99; PX4 SIH ≈ 0.97), which also explains PX4's periodic `[timesync] time jump detected`
warnings. The ULog is the one that started in the run's own time window (up to 120 s before the node).

**Frame alignment.** PX4's local frame (origin where EKF2 first accepted GPS) and the ground-truth frame differ by
a constant offset. Horizontal offset = difference of the two frames' reference latitude/longitude; vertical
offset = mean estimate − truth over the 2 s before arming (after the last EKF2 height reset). Changed on
2026-12-07 from "mean over the 2 s before arming" for all three axes, which failed in PX4 SIH (EKF2 dead-reckons
for ~30 s and resets its position just before arming). Re-evaluating all Gazebo batches with the new method changed
every reported true cross-track mean by less than 0.01 m.

## 5. Statistics

Per batch: mean, standard deviation, min, max over runs (`results/<batch>_aggregate.json`). With N = 5 the
standard deviations are rough; comparisons are reported with the run-to-run spread rather than as significance
tests. SILS-vs-HILS agreement uses the normalised credibility indices of Dai et al. (`uav_common/credibility.py`)
with the tolerance from the reference's own run-to-run spread (`kp_from_spread`, a project choice stated as such).
