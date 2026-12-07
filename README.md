# SILS / HILS for quadrotor and fixed-wing UAV navigation (PX4 · ROS 2 · RflySim)

Honours project: a repeatable simulation test framework that flies the same waypoint missions on a
quadrotor (PX4 `x500`) and a fixed-wing aircraft (PX4 `rc_cessna`) in Software-in-the-Loop (SILS), and
prepares the identical tests for Hardware-in-the-Loop (HILS) on a Pixhawk-class flight controller.

Status and next steps: **[PROGRESS.md](PROGRESS.md)**.

## Environment (verified 2026-12-06)

| Component | Version | Where |
|---|---|---|
| Host OS | Ubuntu 24.04.5 LTS, kernel 7.0.0-44, x86_64, 12 cores, 15 GiB RAM, Intel UHD + RTX 3050 Mobile | host |
| Docker | 29.1.3 | host |
| ROS 2 | Humble (Ubuntu 22.04.5 container `uav_px4`, image `osrf/ros:humble-desktop`) | container |
| PX4-Autopilot | v1.15.4, SITL target `px4_sitl_default` | `~/px4_work/PX4-Autopilot` (bind-mounted at `/root/px4_work`) |
| Gazebo | gz sim 7.9.0 (Garden) | container |
| px4_msgs | branch `release/1.15` | `~/px4_work/ros2_ws` |
| Micro XRCE-DDS Agent | 2.4.2 (`/usr/local/bin/MicroXRCEAgent`) | container |
| MAVROS | 2.17.0 (ros-humble-mavros) | container |
| Python (host tools) | 3.12 + matplotlib, numpy; `.venv` adds pyulog | host |

ROS 2 Humble targets Ubuntu 22.04, so ROS lives in the container and the host stays untouched.
RflySim's 3D engine and CopterSim are Windows programs; see `docs/` for the Windows bridge plan.

## Layout

```
navigation/            shared, simulator-independent code
  uav_common/          geometry, metrics, credibility indices (stdlib only)
  px4_links.py         PX4 transport: uXRCE-DDS (px4_msgs) or MAVROS (used for RflySim / HILS)
quadrotor/             quadrotor offboard waypoint node
fixedwing/             fixed-wing offboard waypoint node (takeoff mode -> offboard path following)
experiments/sils/      scenarios/*.json, run_batch.py, run_campaign.sh, noise_models.py, groundtruth.py,
                       check_wind.py, summarise_campaign.py, worlds/, models/
experiments/hils/      HILS procedure and (later) results
env/                   start_sitl.sh, run_in_container.sh, start_mavros.sh
visualisations/        plot_run.py, plot_batch.py, plot_campaign.py
tests/                 pytest unit tests (no ROS needed)
logs/sils/<batch>/     per-run CSV (20 Hz), events JSON, node stdout
results/               per-batch runs.csv, aggregate.json, overlay plots, ground-truth summaries
docs/                  audit, architecture, methodology, literature review, references
```

## Setup (only what is missing; nothing on the host is reinstalled)

All commands from the project root `~/Honours_Project` unless stated.

1. Container (already exists): `docker start uav_px4`
2. PX4 v1.15.4 inside the container (the host folder `~/px4_work` is the container's `/root/px4_work`):
   ```bash
   docker exec uav_px4 bash -c 'cd /root/px4_work && git clone -b v1.15.4 --recursive --depth 1 --shallow-submodules https://github.com/PX4/PX4-Autopilot.git'
   # shallow clones lack the NuttX tag PX4's version script reads; fetch just that tag:
   docker exec uav_px4 bash -c 'cd /root/px4_work/PX4-Autopilot/platforms/nuttx/NuttX/nuttx && git fetch --depth 1 origin refs/tags/nuttx-10.3.0:refs/tags/nuttx-10.3.0'
   docker exec uav_px4 bash -c 'cd /root/px4_work/PX4-Autopilot && make px4_sitl'
   ```
3. px4_msgs (must match the PX4 release):
   ```bash
   docker exec uav_px4 bash -c 'mkdir -p /root/px4_work/ros2_ws/src && cd /root/px4_work/ros2_ws/src && git clone -b release/1.15 --depth 1 https://github.com/PX4/px4_msgs.git && cd .. && source /opt/ros/humble/setup.bash && colcon build --packages-select px4_msgs'
   ```
4. Host analysis tools: `python3 -m venv --system-site-packages .venv && .venv/bin/pip install pyulog`

## Run

```bash
# unit tests (host)
.venv/bin/python -m pytest -q tests

# one mission by hand: terminal 1
env/start_sitl.sh gz_x500                  # or gz_rc_cessna; sihsim_quadx (PX4 SIH, no Gazebo); HEADLESS=0 for the GUI
# terminal 2
env/run_in_container.sh quadrotor/offboard_waypoints.py --scenario experiments/sils/scenarios/quad_square.json

# repeatable batches (fresh SITL per run, metrics + plots + ground truth)
python3 experiments/sils/run_batch.py --vehicle quadrotor --scenario experiments/sils/scenarios/quad_square.json -n 5 --name quad_wind0
python3 experiments/sils/run_batch.py --vehicle quadrotor --scenario experiments/sils/scenarios/quad_square.json -n 5 --name quad_wind5E --wind 5 0 0
python3 experiments/sils/run_batch.py --vehicle fixedwing --scenario experiments/sils/scenarios/fw_rectangle.json -n 5 --name fw_wind0
python3 experiments/sils/run_batch.py --vehicle quadrotor --scenario experiments/sils/scenarios/quad_square.json -n 5 --name quad_noise10 --noise-scale 10
python3 experiments/sils/run_batch.py --vehicle fixedwing --scenario experiments/sils/scenarios/fw_rectangle.json -n 5 --name fw_mavros --link mavros
python3 experiments/sils/run_batch.py --vehicle quadrotor --scenario experiments/sils/scenarios/quad_square.json -n 5 --name quad_sih --sim sih

# the whole SILS campaign (every batch above and the airspeed-off fixed-wing batches), ~100 min
experiments/sils/run_campaign.sh 5
# after it: tables and figures
python3 experiments/sils/summarise_campaign.py > results/campaign_tables.md
python3 visualisations/plot_campaign.py
# agreement between test setups (credibility indices; later also HILS vs SILS-SIH)
python3 experiments/compare_batches.py --pairs --update-doc
python3 experiments/compare_batches.py --ref quad_wind0 --sim quad_sih
```

`--sim sih` flies PX4's built-in SIH model instead of Gazebo (the same simulator the HILS board runs). PX4 v1.15.4's
fixed-wing SIH needs airframe corrections that `run_batch.py` applies (`SIH_FW_OUTPUT_FIX`); see
`docs/results.md` for what does and does not work.

A run counts as successful only if the node exits 0 (every waypoint reached within its timeout).
Metrics per run: waypoint completion, mission time, cross-track error (mean/RMS/max), altitude error,
heading error; `groundtruth.py` recomputes them from the simulator's true state in PX4's ULog.
