# The HILS flight controller: full record (borrowed lab board, 2026-12-07)

Everything about the board used for HILS is recorded here, so the report can be written without having it again.
All values were read from the board itself over USB: from the PX4 ULogs, ArduPilot's MAVLink replies, and its
SD card over MAVFTP. Where a statement is an inference rather than a reading, it says so.

## 1. Identity

| Item | Value | Source |
|---|---|---|
| Board family | Pixhawk 1 class: FMUv2/FMUv3 hardware, STM32F427 main MCU + I/O co-processor | below |
| Exact model | **Not certain.** Most likely a full-size Pixhawk 1–compatible board (e.g. a "2.4.8"-style clone). See the reasoning below. | inference |
| Main MCU | STM32F42x (STM32F427), silicon **rev 3**, 168 MHz Cortex-M4F | PX4 `sys_mcu`; px_uploader "Chip: 20016419, Revision: 3" |
| Flash | **2 MB** (2,080,768 bytes usable by firmware); rev 3 silicon, so no 1 MB errata limit | px_uploader |
| MCU serial number / UID | `3A0033000E51383531383639` (USB serial); PX4 GUID `000100000000393638313538510e0033003a` | USB descriptor, PX4 ULog `sys_uuid` |
| Bootloader | ArduPilot bootloader, USB product name `fmuv3-BL`, protocol rev 5, **board ID 9** (FMUv2/v3 family) | px_uploader, USB descriptor |
| USB IDs | ArduPilot: `1209:5741` "ArduPilot Pixhawk1"; PX4: `26ac:0011` "3D Robotics PX4 FMU v2.x" | `lsusb` |
| PX4 hardware detection | `ver_hw = PX4_FMU_V3`, `ver_hw_subtype = V2M` (the board's version pins read as the "FMUv2 mini" pattern, `HW_VER_FMUV2MINI_STATE 0xA`) | PX4 ULog |
| ArduPilot `board_version` | 589824 (= board ID 9 << 16) | AUTOPILOT_VERSION |

**Why "Pixhawk 1–compatible clone":**
- **Pins vs sensors:** the hardware-version pins read as Pixhawk Mini, but PX4's own Pixhawk Mini definition
  (`boards/px4/fmu-v3/src/spi.cpp`) has an **ICM20608** IMU. This board has an **MPU6000**.
- **Outputs:** ArduPilot reports **14 PWM outputs** (`RCOut: PWM:1-14`): 8 from the I/O co-processor plus 6 from
  the main MCU. That is the full-size Pixhawk 1 layout; a Pixhawk Mini has 8.
- **Firmware:** the board was running ArduPilot's `Pixhawk1` firmware, which suits it.
- **Still to do:** confirm the exact model from the label or case when convenient. It doesn't affect the results.

## 2. Sensors (ArduPilot device IDs, decoded with ArduPilot Copter-4.7.3's own tables)

| Sensor | Device ID | Decoded |
|---|---|---|
| Accelerometer (only one detected) | `INS_ACC_ID` 1246218 | **MPU6000**, SPI bus 1 |
| Gyroscope (only one detected) | `INS_GYR_ID` 2163722 | **MPU6000**, SPI bus 1 |
| Barometer | `BARO1_DEVID` 721674 | **MS5611**, SPI bus 1 |
| Compass (in use, external) | `COMPASS_DEV_ID2` 658945 | **IST8310**, external I2C bus 0, address 0x0E (normally inside the GPS module) |
| Compass (priority 1, not detected on 2026-12-07) | `COMPASS_PRIO1_ID` 466441 | **HMC5883**, I2C bus 1, address 0x1E |

- **IMU and barometer:** only one IMU and one barometer are registered (`INS_ACC2_ID`, `INS_GYR2_ID` and
  `BARO2_DEVID` are 0).
- **During HILS:** none of these sensors were used. With `SYS_HITL 2`, PX4's SIH replaces every sensor with
  simulated ones (the ULog device IDs, e.g. accel 1310988, are SIH's).

## 3. Interfaces and how the lab had it configured (ArduCopter 4.7.3)

| Item | Setting |
|---|---|
| Vehicle | ArduCopter, `FRAME_CLASS 1` (quad), `FRAME_TYPE 1` (X) |
| USB (`SERIAL0`, OTG1) | MAVLink 2 |
| TELEM1 (`SERIAL1`, UART2) | MAVLink 2, 57600 baud, flow control `BRD_SER1_RTSCTS 2` (auto) |
| TELEM2 (`SERIAL2`, UART3) | MAVLink 2 |
| GPS (`SERIAL3`, UART4) and `SERIAL4` (UART8) | GPS protocol (5); `GPS1_TYPE 1` (auto-detect) |
| `SERIAL5` (UART7) | disabled (−1) |
| PWM outputs | 14 (`RCOut: PWM:1-14`), `MOT_PWM_TYPE 0` (normal PWM) |
| RC input | `RC_PROTOCOLS 1` (all protocols) |
| Battery | `BATT_MONITOR 4` (analog voltage and current), `BATT_CAPACITY` 2200 mAh |
| Safety switch | `BRD_SAFETY_DEFLT 0` (off at boot) |
| Estimator | EKF3 (boot messages: "AHRS: EKF3 active", tilt and yaw alignment complete) |
| Lua scripting | `APM/scripts/auto_drop.lua` (12,431 bytes; boot message "DROP: auto_drop.lua loaded", "DROP: SAFE"). This is the lab's payload-drop script, kept unchanged. |
| SD card (after the clean-up) | `APM/` (`LOGS`, `STRG_BAK`, `scripts`) and `System Volume Information/`. This is the state the board was in before PX4. |

## 4. What was done to it, and the state it was returned in

| When (2026-12-07, IST) | Action |
|---|---|
| 15:21 | Backup of all 1018 ArduPilot parameters (`hardware/pixhawk1_ardupilot_params.csv`); firmware ArduCopter **4.7.3** (git `d9c5097c`, ChibiOS `d103983f`) |
| 15:23 | PX4 **v1.15.4** `px4_fmu-v3_default` flashed (built locally from the SITL source tree because v1.15.4 has no official FMUv3 binary; 2,063,349 bytes = 99.16 % of flash; SHA-256 `e535f774c8f6984e9003e8afec42f6623b1f076e5f0511623e0644eb776a41a7`) |
| 15:25–15:59 | HILS-SIH: quad airframe 1100 (5 runs), fixed-wing airframe 1101 (attempts); results in `results.md` §8 |
| 16:01 | ArduCopter 4.7.3 `Pixhawk1` firmware flashed back (official `firmware.ardupilot.org/Copter/stable-4.7.3/Pixhawk1/arducopter.apj`) |
| 16:03 | Parameters restored (`experiments/hils/restore_ardupilot.py`) |
| 16:30 | PX4 leftovers deleted from the SD card over MAVFTP: `log/` (12 sessions, copies on the laptop), `dataman`, `parameters_backup.bson`, `param_import_fail.*` |
| 16:33 | Full re-check: **1018/1018 parameters present; 1010 identical to the backup.** The 8 that differ are all expected: gyro offsets and their calibration temperature (re-measured at every boot), ground pressure (measured at every boot), `STAT_BOOTCNT` and `STAT_RUNTIME` (counters), and `MIS_TOTAL` 1 → 0 (the stored mission had only its home point). Accelerometer and compass calibrations (`INS_ACCOFFS_*`, `INS_ACCSCAL_*`, `COMPASS_OFS2_*`) are identical. |

The lab should still check the board in Mission Planner or QGroundControl, with the GPS/compass connected, before it
flies, as after any reflash.

## 5. How it performed as a HILS platform (PX4 v1.15.4 + SIH)

| Item | Value |
|---|---|
| CPU load, SIH quad, idle on the ground | ~66 % (34.5 % idle) |
| CPU load, SIH fixed-wing, idle on the ground | ~54 % (44.6 % idle) |
| Biggest loads | `wq:rate_ctrl` ~8–13 %, `wq:INS0` (EKF2) ~11 %, `sih` ~7 %, MAVLink USB instance ~13 % |
| EKF2 update time | avg 613 µs, max 2.6 ms (dt 10 ms) |
| Logger | `SDLOG_PROFILE 131`, ~67 KiB/s, occasional dropouts (2 × < 20 ms at idle) |
| Reboot time over USB until MAVLink is back | ~9 s |
| ULog download over USB (MAVLink log protocol) | ~225 kB/s (a 4.6 MB run log in ~20 s) |
| Quadrotor HILS | 5/5 missions completed |
| Fixed-wing HILS | no completed mission (runway takeoff; see `results.md` §8.2) |

## 6. Files kept

| File | Contents |
|---|---|
| `hardware/pixhawk1_ardupilot_params.csv` (repo) | the lab's 1018 ArduPilot parameters (`NAME,value`) |
| `~/px4_work/hils_downloads/ardupilot_backup/auto_drop.lua` (laptop only) | copy of the lab's Lua script (not our code, so not in the repo) |
| `~/px4_work/hils_downloads/ardupilot_backup/sys_uarts.txt` (laptop only) | ArduPilot's UART map (`SERIALn` to `UARTx`) |
| `~/px4_work/hils_downloads/fmu-v3/px4_fmu-v3_default_v1.15.4_local.px4` (laptop only) | the exact PX4 image flown |
| `~/px4_work/hils_downloads/ardupilot_restore/arducopter_4.7.3_Pixhawk1.apj` (laptop only) | the ArduCopter image restored |
| `~/px4_work/hils_logs/hils_quad/`, `hils_fw_failed/` (laptop only) | all 12 board ULogs |
