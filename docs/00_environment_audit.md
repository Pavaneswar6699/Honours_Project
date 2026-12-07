# Environment audit (re-done 2026-12-07 after the data loss)

All values below were read from the machine with commands, not assumed.

| Component | Detected version | Status | Required action |
|---|---|---|---|
| Ubuntu (host) | 24.04.5 LTS, kernel 7.0.0-44-generic, x86_64 | OK | none |
| CPU / RAM | 12 logical cores, 15 GiB | OK for 1 SITL + Gazebo headless (≈ 25–30 % of one core each, measured) | none |
| GPU | Intel Alder Lake-P UHD + NVIDIA RTX 3050 Laptop (driver 595.99.02) | OK; Gazebo runs headless for batches | none |
| Docker | 29.1.3; user in group `docker` | OK | none |
| ROS 2 | Humble, inside container `uav_px4` (Ubuntu 22.04.5, image `osrf/ros:humble-desktop`, host network, `/dev/dri` mapped) | OK (survived the data loss) | none |
| ROS on host | none (Humble targets 22.04) | by design | none — keep ROS in the container |
| PX4-Autopilot | v1.15.4 in `~/px4_work/PX4-Autopilot` (= `/root/px4_work` in the container) | **was deleted; re-cloned and built 2026-12-06** | done (shallow clone + NuttX tag 10.3.0 for the version header) |
| PX4 SITL targets | `gz_x500` (4001), `gz_rc_cessna` (4003), `sihsim_quadx` (10040), `sihsim_airplane` (10041) | built | none |
| Gazebo | gz sim 7.9.0 (Garden); measured real-time factor ≈ 1.0 headless | OK | none |
| MAVLink / MAVROS | ros-humble-mavros 2.17.0 in the container | OK | none |
| DDS | Micro XRCE-DDS Agent 2.4.2 (`/usr/local/bin`), px4_msgs `release/1.15` in `~/px4_work/ros2_ws` | agent OK; **workspace was deleted, rebuilt 2026-12-06** | done |
| QGroundControl | not installed | needed only for HILS firmware flashing / params | AppImage when the board arrives (no install) |
| Serial access | user not in `dialout`; container has no serial device mapped | needed only for HILS | see `hils_plan.md` §3 (ask before changing groups) |
| RflySim | no files on the Linux side; NTFS partition labelled "Windows" (`nvme0n1p3`, 325 GB) | not installed | install on Windows (RflySim's simulator components are Windows programs **[verify in RflySim docs]**) |
| Python (host) | 3.12.3, matplotlib 3.11, numpy 2.5, pytest 7.4; project `.venv` (system site packages + pyulog) | OK | none |

## Data loss (2026-12-06)
`~/Honours_Project`, `~/px4_work`, the trash and `~/Downloads`/`~/Documents` were cleared between sessions.
Recovery and rebuild are recorded in `PROGRESS.md`. Recommendation: keep an off-laptop copy of the project
(private Git remote under the student's own identity, or a USB drive) — this laptop is shared.
