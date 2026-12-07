# HILS plan and procedure: **run on a Pixhawk 1 on 2026-12-07** (results in `results.md` §8)

The plan below was written for a Pixhawk 6C / CUAV V5 Nano. The board actually used was a Pixhawk 1 (FMUv3, PX4 built locally because v1.15.4 has no official FMUv3 binary); see `hils_quickstart.md`.

**Quick-start command sheet for the board session: [`hils_quickstart.md`](hils_quickstart.md).** Tooling (`env/start_hils_container.sh`, `experiments/hils/hils_board.py`, `experiments/hils/run_hils.py`) implemented and tested end to end against PX4 SITL SIH on 2026-12-07.

Facts marked ✔ were verified in the PX4 v1.15.4 source tree (`~/px4_work/PX4-Autopilot`) on 2026-12-07.
Items marked **[verify ...]** still need checking on the real board. SIH per PX4 v1.15 docs [D3]: supports quadrotors,
fixed-wing and VTOL tailsitters, all boards except FMUv2 (Pixhawk 6C = FMUv6C, CUAV V5 Nano = FMUv5), community
supported and "known to work in PX4 v1.14" → must be confirmed on v1.15.4. References: `references.md`.

## 1. Which HIL mode, and why

| Option | Quadrotor | Fixed-wing | Verdict |
|---|---|---|---|
| Classic HITL (PC simulator sends `HIL_SENSOR`/`HIL_GPS` over USB) | airframe `1001_rc_quad_x.hil` ✔ | **no fixed-wing HITL airframe in v1.15.4** (only 1001 quad, 1002 VTOL) ✔ | PX4 v1.15: "HITL for multicopters (using jMAVSim or Gazebo Classic) and VTOL (using Gazebo Classic)" [D2] — not gz-sim |
| **SIH — Simulation-In-Hardware** (physics + sensors run on the flight controller) | `1100_rc_quad_x_sih.hil` ✔ | `1101_rc_plane_sih.hil` ✔ | **chosen**: same mode for both airframes, no PC simulator in the loop |
| RflySim HIL (CopterSim on Windows) | supported per RflySim docs [D12], [D13] | RflySim docs describe fixed-wing SIL/HIL; peer-reviewed RflySim evaluations found are multicopter only (literature_review.md §6) | optional second route (MAVROS link already implemented) |

Both SIH airframes set `SYS_HITL 2` ✔. Pixhawk 6C (`boards/px4/fmu-v6c`) and fmu-v5 boards (CUAV V5 Nano uses the
`px4_fmu-v5` target; there is no separate `boards/cuav/v5nano` ✔) build with `CONFIG_MODULES_SIMULATION_SIMULATOR_SIH=y` ✔.

**Controlled comparison.** SIH's vehicle models are not the Gazebo ones (the plane SIH is a 0.3 kg aircraft:
`SIH_MASS 0.3`, `SIH_VEHICLE_TYPE 1` ✔), so HILS-SIH is compared against **SILS-SIH** — the same SIH code
running in SITL (`make px4_sitl sihsim_quadx` / `sihsim_airplane`, airframes 10040 / 10041 ✔). Differences
then come from the hardware (MCU timing, scheduling, serial link), not from a different dynamics model.
SILS-Gazebo vs SILS-SIH separately measures model sensitivity.

## 2. Hardware and connections

- Flight controller: Holybro Pixhawk 6C or CUAV V5 Nano (from the lab), micro-SD card inserted (ULog).
- USB data cable to the laptop. **No propellers, motors or battery needed** (SIH outputs go to the internal
  simulator; `CBRK_SUPPLY_CHK` and `CBRK_IO_SAFETY` are set by the airframe ✔).
- No RC transmitter needed (offboard control; same failsafe parameters as in SILS).

## 3. Procedure

1. **Firmware v1.15.4** (same version as SILS). Already downloaded: `~/px4_work/hils_downloads/px4_fmu-v6c_default_v1.15.4.px4`
   / `px4_fmu-v5_default_v1.15.4.px4` (official release; check with `sha256sum -c SHA256SUMS`). Flash with
   QGroundControl (`~/px4_work/hils_downloads/QGroundControl-x86_64.AppImage`, `chmod +x`, runs without install)
   → Vehicle Setup → Firmware → Advanced → custom firmware file. Serial access needs the user in
   group `dialout` (`sudo usermod -aG dialout $USER`, re-login) — a system change on this laptop, ask first.
2. **Airframe**: set `SYS_AUTOSTART` = 1100 (quad SIH) or 1101 (plane SIH), reboot. Check `SYS_HITL` = 2.
   **Plane only:** also set `CA_SV_CS1_TRQ_P = -1`. PX4 v1.15.4's `simulator_sih` applies the elevator with the
   opposite sign to PX4's control allocation (fixed upstream in v1.16.0, which negates it in `sih.cpp`); in SILS-SIH
   the plane only took off with this correction (results.md §4). Airframe 1101's output mapping
   (`HIL_ACT_FUNC1..4` = 201, 202, 203, 101) and aileron definition (type 2, +0.5) already match SIH, so the other
   two SITL corrections are not needed on the board **[verify on board]**.
3. **Logging**: `SDLOG_MODE` = 1 (from boot until disarm, same as SITL) so `groundtruth.py` can read
   `vehicle_local_position_groundtruth` from the SD-card ULog (SIH publishes ground truth **[verify on board]**).
4. **ROS link**: the container has host networking but no serial device. Snapshot it once (also a backup):
   ```bash
   docker commit uav_px4 uav_px4_snapshot:2026-12
   # with the board plugged in (device name from: ls /dev/ttyACM*)
   docker run --rm -it --net=host --device=/dev/ttyACM0 -v ~/px4_work:/root/px4_work uav_px4_snapshot:2026-12 bash
   ```
   In that container start MAVROS with `FCU_URL=serial:///dev/ttyACM0:921600 env/start_mavros.sh` (MAVLink on
   USB; baud is ignored for USB CDC) and run the unchanged nodes with `--link mavros`. (uXRCE-DDS over serial
   is the alternative: `MicroXRCEAgent serial --dev /dev/ttyACM0 -b 921600` with `UXRCE_DDS_CFG` set to the
   USB/serial port **[verify port mapping]**.)
5. **Runs**: same scenarios (`quad_square.json`, `fw_rectangle.json`), 5 runs each, power-cycle the board
   between runs (equivalent of "fresh SITL per run"). Copy the SD-card ULogs to `logs/hils/<batch>/`.
6. **Same evaluation**: `metrics.py`, `groundtruth.py --run`, `plot_batch.py`, and SILS-SIH vs HILS-SIH
   agreement: `python3 experiments/compare_batches.py --ref <hils batch> --sim quad_sih` (and `fw_sih`) —
   Dai et al. indices with HILS as reference, already used for the SILS comparisons in results.md §5.

## 4. What is pending

| Item | Status |
|---|---|
| Board in hand | **Awaiting hardware** |
| `sihsim_quadx` / `sihsim_airplane` support in `start_sitl.sh` + `run_batch.py --sim sih` (SILS-SIH baseline) | **Implemented**; quadrotor SILS-SIH batch `quad_sih` flown (results.md). Fixed-wing SIH: see results.md §4 |
| Firmware v1.15.4 for Pixhawk 6C (`px4_fmu-v6c`) and fmu-v5 | **Ready**: built locally with PX4's ARM GCC 9-2020-q2 (FLASH 98.74 % on v6c) and the official release binaries downloaded to `~/px4_work/hils_downloads/` (SHA-256 in `SHA256SUMS`) |
| QGroundControl | **Ready**: v5.1.5 AppImage in `~/px4_work/hils_downloads/` (no install needed) |
| Firmware flash, airframe, MAVROS over USB, 5+5 runs | **Awaiting hardware** |
| HILS results | none — none will be reported until runs on the board exist |
