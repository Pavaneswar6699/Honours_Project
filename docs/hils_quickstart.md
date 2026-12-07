# HILS quick-start: command sheet for the session with the board

Every step below was first tested against PX4 SITL SIH, then run on a lab Pixhawk 1 on 2026-12-07 (results: `results.md` §8).
Background and rationale are in `hils_plan.md`. Run all commands from the project root (`~/Honours_Project`) on the host.
The helper scripts run inside the `uav_hils` container, which can see USB serial devices. No `dialout` group, QGC
or SD-card reader is needed.

**Before you start:**
- Insert the micro-SD card in the board: PX4 writes its ULogs there.
- You don't need propellers, a battery or an RC transmitter.
- Plug the board into the laptop by USB and **wait about 10 s**: ModemManager may probe `/dev/ttyACM0` right after
  plug-in.

`B=` below is short for `CONT=uav_hils env/run_in_container.sh experiments/hils/hils_board.py`.

| # | Step | Command | Time |
|---|---|---|---|
| 1 | Container + find board | `env/start_hils_container.sh` → expect `board serial device: /dev/serial/by-id/...` | 10 s |
| 2 | Board info | `$B info` | 10 s |
| 3 | Flash v1.15.4 (only if `info` shows a different version) | Pixhawk 6C: `$B flash /root/px4_work/hils_downloads/px4_fmu-v6c_default_v1.15.4.px4` <br> CUAV V5 Nano: same with `px4_fmu-v5_default_v1.15.4.px4` | 1–2 min |
| 4 | Quad SIH airframe + params | `$B setup quad` → every line `OK`, ends with `SYS_HITL=2` | 1–2 min |
| 5 | Quad HILS batch | `python3 experiments/hils/run_hils.py --vehicle quadrotor -n 5 --name hils_quad` | ~10 min |
| 6 | Download board logs | `$B logs /root/px4_work/hils_logs/hils_quad --last 6` | ~1 min per 30 MB |
| 7 | Ground truth | `.venv/bin/python experiments/sils/groundtruth.py --batch hils_quad --log-kind hils --ulog-dir ~/px4_work/hils_logs/hils_quad` | 30 s |
| 8 | SILS vs HILS | `python3 experiments/compare_batches.py --ref hils_quad --sim quad_sih` | 5 s |
| 9 | FW SIH airframe + params | `$B setup fw` | 1–2 min |
| 10 | FW HILS batch | `python3 experiments/hils/run_hils.py --vehicle fixedwing -n 5 --name hils_fw` | ~15 min |
| 11 | FW logs, ground truth, compare | Steps 6–8 with `hils_fw` and `--sim fw_sih` | 3 min |

Set the shorthand first:
`B="env CONT=uav_hils env/run_in_container.sh experiments/hils/hils_board.py"` (then use `$B info`, etc.)

**Total time with the board:** about 45–60 min.
- Steps 1–6 and 9–10 need the board connected. Step 6 (download) must finish before you unplug.
- Steps 7, 8 and 11 work offline.
- Do step 6 for the quad **before** step 9.

## What each step does

- **`setup`**:
  - If `SYS_AUTOSTART` differs, it resets all params, sets airframe 1100 (quad) or 1101 (fixed-wing) and reboots.
  - Sets and reads back `COM_RC_IN_MODE 1`, `CBRK_USB_CHK 197848`, `NAV_DLL_ACT 0`, `SDLOG_MODE 1`,
    `SDLOG_PROFILE 131` and `EKF2_REQ_GPS_H 0.5`.
  - Fixed-wing only: also sets `CA_SV_CS1_TRQ_P -1` (the elevator sign fix also used in SILS-SIH) and
    `FW_USE_AIRSPD 1`.
  - Reboots, then checks that `SYS_HITL == 2`.
  - It talks to the PX4 MAVLink shell over USB, so QGC is not needed.
- **`run_hils.py`**, for each run:
  - reboots the board, which gives fresh SIH state and a new ULog (equivalent to a fresh SITL per SILS run);
  - starts MAVROS on `serial://<board>:921600`;
  - flies the **unchanged** mission node with `--link mavros`, under a 900 s watchdog;
  - stops MAVROS.
  - Outputs go to `logs/hils/<batch>/` and `results/<batch>_runs.csv` / `_aggregate.json`, in the same format as SILS.
- **`logs`**:
  - Downloads the newest N ULogs over MAVLink (`LOG_REQUEST_DATA`) and re-requests any missing pieces.
  - Tested on SITL: a 29.7 MB log arrived complete at 620 kB/s, with no dropouts and the 4 `*_groundtruth`
    topics present.
  - USB speed on the board has not been measured yet.
  - `--last 6` covers the 5 runs plus the boot after `setup`. `groundtruth.py --ulog-dir` matches each run to its
    ULog by trajectory fit, so extra logs do no harm.

## If something goes wrong

| Symptom | Fix |
|---|---|
| `no board detected` | Replug the board, wait 10 s, then rerun step 1. Check `ls /dev/ttyACM*` on the host. |
| `info` hangs / no heartbeat | Wait for the boot to finish, or replug. A board stuck in the bootloader shows up only during `flash`. |
| `flash` can't find the board | Unplug it, start the `flash` command, then plug it in again within 10 s (px_uploader waits for the bootloader). |
| A `setup` line prints `MISMATCH` | Run `setup` again. If it persists: `$B shell "param show NAME"`. |
| MAVROS not connected within 60 s | See `~/px4_work/mavros.log`. Check that no other program (QGC) holds the port. |
| Mission node fails preflight (EKF / GPS) | `$B shell "commander check"` shows the reason. Give SIH another 20–30 s after boot. |
| Log download slow | Use `--last` with only the run logs. Fallback: copy `/log` from the SD card with any card reader later; the logs stay on the card. |
| Fixed-wing doesn't take off / flies inverted | Check `$B shell "param show CA_SV_CS1_TRQ_P"` is −1; see `results.md` §2.1 (SIH fix). |

After the session: `env/start_hils_container.sh --remove` deletes the container. The snapshot image
`uav_px4_snapshot:2026-12` is kept (about 3.6 GB; delete it with `docker rmi` if space is needed).

## Borrowed board: flash PX4 and restore it afterwards (as done with the Pixhawk 1)

The board's full specification and the restore log are in `hils_board.md`.

- **Before flashing PX4:**
  - Save what the board runs and its parameters. On 2026-12-07 this was a pymavlink
    `PARAM_REQUEST_LIST` dump to `~/px4_work/hils_downloads/ardupilot_backup/pixhawk1_ardupilot_params.csv`
    (ArduCopter 4.7.3).
  - Get the matching ArduPilot firmware
    (`https://firmware.ardupilot.org/Copter/stable-<ver>/<board>/arducopter.apj`).
- **Pixhawk 1 / FMUv3:** PX4 v1.15.4 has no official binary for it. Build it in the container:
  `export PATH=/opt/gcc-arm-none-eabi-9-2020-q2-update/bin:$PATH; make px4_fmu-v3_default`. The result uses 99 %
  of flash and includes SIH.
- **Fixed-wing on hardware:** airframe 1101 already reverses the elevator (`HIL_ACT_REV 2`), so `setup fw` keeps
  `CA_SV_CS1_TRQ_P` at +1. Setting −1, as in SITL, reverses the elevator twice.
- **Restore:**
  1. Flash ArduPilot back: `$B flash /root/px4_work/hils_downloads/ardupilot_restore/arducopter_4.7.3_Pixhawk1.apj`
  2. Restore the parameters: `CONT=uav_hils env/run_in_container.sh experiments/hils/restore_ardupilot.py <backup.csv>`

  Remaining differences are expected only for values the board re-measures at boot (gyro offsets, ground
  pressure) and for devices that aren't connected.
- **SD card:** PX4 leaves `log/`, `dataman`, `parameters_backup.bson` and `param_import_fail.*` on it. They were
  deleted over MAVFTP (pymavlink `mavftp`) once the logs were downloaded, leaving only `APM/` as before.
