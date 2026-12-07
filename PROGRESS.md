# Project progress record

Status keys: **Tested** (ran and verified) · **Implemented** (code exists, not run since rebuild) ·
**Partial** · **Not tested** · **Awaiting hardware** · **Blocked**.

## 2026-12-06 — data-loss recovery

Between sessions, `~/Honours_Project` was emptied, `~/px4_work` (PX4 source + build + ROS 2 workspace) was
deleted, the trash was emptied and `~/Downloads` / `~/Documents` (downloaded papers) were cleared. Not intentional.

Recovered from the container copy `uav_px4:/root/honours` (made by `env/run_in_container.sh` before the loss);
the untouched recovery copy is in `_recovered_from_uav_px4/`:
- all Python code: `navigation/` (uav_common geometry/metrics/credibility, px4_links), `quadrotor/`,
  `fixedwing/`, `experiments/sils/` (run_batch, noise_models, groundtruth)
- scenarios (`quad_square`, `fw_rectangle`, `fw_rectangle_pursuit`), wind/noise worlds and noise-scaled models
- logs: `logs/sils/fw_mavros/run05` (fixed-wing via MAVROS), early CSVs in `_recovered_from_uav_px4/uav_logs`

Rebuilt this session:
| Item | Status |
|---|---|
| PX4 v1.15.4 clone + `make px4_sitl` (shallow; NuttX tag 10.3.0 fetched for the version header) | Tested (build exit 0) |
| `~/px4_work/ros2_ws` with px4_msgs `release/1.15` | Tested (colcon build exit 0) |
| `.venv` (system site packages + pyulog) | Tested |
| `env/run_in_container.sh`, `env/start_sitl.sh` (default world) | Tested (smoke_quad) |
| `env/start_sitl.sh` with WORLD_FILE / MODELS_DIR | see test log |
| `env/start_mavros.sh` | fixed (namespace); re-test in campaign batch fw_mavros |
| `visualisations/plot_run.py`, `plot_batch.py` | Tested |
| `tests/` (19 tests: geometry, frames, credibility, metrics, noise scaling, ground-truth time fit) | Tested, 19 pass |
| README.md, PROGRESS.md | written |

Lost and NOT yet rebuilt: literature notes + IEEE references (agent rebuilding), how_it_works.md,
all batch results/plots from 2026-12-01/02 (must be re-flown; earlier numbers are not quoted
anywhere because they cannot be verified), the downloaded research papers.

## Test log

| Date | Batch | Result |
|---|---|---|
| 2026-12-06 | `smoke_quad` (quad_square, DDS, default world, n=1) | completed 4/4 WPs; est. cross-track RMS 0.21 m, true 0.29 m; ULog time fit 1.1 cm RMS |
| 2026-12-06 | `smoke_fw` (fw_rectangle, DDS, default world, n=1) | completed 4/4 WPs, mission 71.9 s; ground truth evaluated |
| 2026-12-06 | `smoke_quad_noise` (quad, wind 5 m/s E + 10x IMU/baro noise, n=1) | 4/4 WPs, but PX4 data stopped at t=29.8 s during LAND (ULog ends at the same time = PX4 process stopped; console log lost). Node ran on to its 90 s LAND timeout and still reported completed → **watchdog added** (below) |
| 2026-12-07 | `dbg_quad_wind_noise` (same conditions, n=1) | completed, landed; ground truth valid (fit 1.1 cm). Freeze not reproduced → intermittent; watched for in the campaign |
| 2026-12-07 | `smoke_fw_mavros` (fw via MAVROS, n=1) | FAILED: MAVROS connected but node got no data. Cause: MAVROS 2.17 px4.launch defaults to namespace "" ; nodes use /mavros/*. Fixed in env/start_mavros.sh (`namespace:=mavros`, topics verified with ros2 topic list) |
| 2026-12-07 | Gazebo real-time factor, custom wind/noise world | 0.995–0.999 (gz topic /world/default/stats) |

| 2026-12-07 | `quad_wind0` (n=5) | 5/5 completed, 5/5 landed + disarmed |
| 2026-12-07 | `quad_wind5E` (n=5) | 4/5 completed. run05: no PX4 data in 30 s (SITL/agent start fault, never flew — infrastructure, not navigation). Landing confirmed in only 2 of the 4 flown runs (run01, run04 not) |
| 2026-12-07 | wind check (`experiments/sils/check_wind.py`) | mean east component of thrust direction: 0.000 ± 0.001 in all 5 quad_wind0 runs, −0.06 in the wind+noise run → world wind acts on x500 even though the world loads no WindEffects system |

**Finding — landing not confirmed under disturbance (verified from ULogs, quad_wind5E run01/run04):**
true height on the ground (groundtruth z = 0.01 m, std 0 over the last 30 s) while the EKF2 estimate stayed
0.6–1.6 m above ground with estimated vz ≈ −0.2 m/s; `vehicle_land_detected.landed` = 0 at the end, so PX4 never
disarmed. Barometer was fine (baro_alt 0.22 m before takeoff, 0.23 m after landing, innovation ≈ 0). EKF2 uses
GPS as height reference (`EKF2_HGT_REF=1`, baro as aiding); GPS height innovation at the end −0.86 m (wind run)
and +1.10 m (no-wind run) → once the vehicle sits armed on the ground, the estimate follows simulated GPS height
noise. Not yet explained: why the land detector misses touchdown in wind/noise but not in calm air (hypothesis:
wind load / noise keeps its vertical-movement or thrust conditions from settling) — candidate follow-up batch:
`--param EKF2_HGT_REF=0` (baro reference).

Code changes 2026-12-07:
- `quadrotor/offboard_waypoints.py` (inherited by the fixed-wing node): stale-data watchdog (no position update for
  2 s → end run, `px4_data_lost_s` in events JSON); `landed` field; LAND timeout now logged as an error.
- `experiments/sils/run_batch.py`: `px4_data_lost` column in runs.csv.
- `experiments/sils/run_campaign.sh`: the full SILS campaign (8 batches) — started 2026-12-07 01:40.

## 2026-12-07 — campaign, SIH, firmware, literature

| Item | Status |
|---|---|
| SILS campaign (`run_campaign.sh`): quad_wind0, quad_wind5E, quad_noise10, fw_wind0, fw_mavros, fw_inflight_wind5E, fw_inflight_noise10 | **Tested** — results in `docs/results.md` |
| Control batch `fw_inflight_wind0` (airspeed off, no wind) | **Tested**, 5/5 — shows the airspeed-off setting alone slows the aircraft (mission 104.9 s vs 71.5 s) |
| `--sim sih` in `start_sitl.sh` / `run_batch.py` (PX4 SIH, no Gazebo) | **Tested**: `quad_sih` 5/5 completed + landed |
| Fixed-wing SIH (`sihsim_airplane`) | three PX4 v1.15.4 airframe/model faults found (output mapping, aileron sign, elevator sign; all fixed upstream in v1.16.0), corrected at runtime by `SIH_FW_OUTPUT_FIX`. **Tested**: `fw_sih` 5/5 completed, ground truth valid 5/5 |
| Landing follow-up `quad_wind5E_baro` (`EKF2_HGT_REF=0`) | **Tested**: 5/5 landings confirmed vs 2/4 with GPS height reference (results.md §2.1) |
| `groundtruth.py` fixes (log pairing, frame offset from reference lat/lon, time fit from arming, joint (a, c) refinement) | **Tested**: all batches re-evaluated, reported metrics changed < 0.01 m |
| `summarise_campaign.py` (tables → `docs/results.md`), `check_wind.py`, `plot_campaign.py` | **Tested** |
| Wind acts on the quad (5-run check) and fixed-wing leg speeds vs control | **Tested** (results.md Q3, F4) |
| Firmware v1.15.4 for fmu-v6c and fmu-v5: local build (ARM GCC 9-2020-q2 in /opt) + official binaries + QGC 5.1.5 AppImage in `~/px4_work/hils_downloads/` | **Ready** for HILS |
| Literature review (33 papers, 20 docs) + IEEE references | written (`docs/literature_review.md`, `docs/references.md`); 4 DOIs spot-checked via Crossref |
| Comparison stage: `experiments/compare_batches.py` (Dai et al. indices between batches; HILS-ready) | **Tested** on 5 SILS pairs — results.md §5 (link agrees; Gazebo vs SIH disagrees → HILS must be compared with SILS-SIH) |
| Unit tests | 20 pass |

## Pending (in order)
1. HILS: **done on a lab Pixhawk 1 (FMUv3) on 2026-12-07**. Quadrotor `hils_quad` 5/5 completed, compared with `quad_sih`. Fixed-wing: no completed mission (SIH runway takeoff too marginal on the board), diagnosed; see `docs/results.md` §8. Board returned with ArduCopter 4.7.3 and its parameters restored.
   Background in `docs/hils_plan.md`; ready: firmware files, QGC, MAVROS serial route, SILS-SIH baselines `quad_sih` / `fw_sih`.
   Needs (ask first, system change): user in group `dialout` for USB serial access.
2. RflySim on the Windows partition — **Not started** (Windows-only).
3. Open questions in results.md: bimodal upwind groundspeed (F4), shorter missions with noise (F5); the
   landing finding (Q4) is supported by the baro-reference batch but the land-detector mechanism is not traced.
4. Thesis write-up: results.md + sils_methodology.md + literature_review.md are the source material; figures
   `results/campaign_*.png`, `results/<batch>_overlay.png`.
5. Back up the project off this laptop (private remote under your own account, or a USB copy) — the data loss
   of 2026-12-06 could repeat. No commits were made from this laptop (friend's git identity).
