
### Quadrotor (quad_square: 4 WPs, 0.5 m sphere, 1 s hold)

| Batch | Condition | Completed | Mission time [s] | Cross-track, estimated [m] | Cross-track, true [m] | Altitude error, estimated [m] | Altitude error, true [m] | Horiz. estimation error [m] | Vert. estimation error [m] | Truth runs used | Worst time-fit residual [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `quad_wind0` | nominal, Gazebo x500 | 5/5 | 14.18 ± 0.77 | 0.16 ± 0.02 | 0.25 ± 0.04 | 0.08 ± 0.03 | 0.21 ± 0.08 | 0.23 ± 0.01 | 0.16 ± 0.07 | 5/5 | 0.01 |
| `quad_wind5E` | wind 5 m/s towards E | 4/5 | 14.10 ± 0.44 | 0.22 ± 0.01 | 0.32 ± 0.04 | 0.10 ± 0.04 | 0.44 ± 0.21 | 0.23 ± 0.03 | 0.47 ± 0.19 | 4/5 | 0.03 |
| `quad_noise10` | IMU + baro noise x10 | 5/5 | 35.83 ± 10.38 | 0.21 ± 0.04 | 0.31 ± 0.06 | 0.54 ± 0.26 | 2.14 ± 1.15 | 0.24 ± 0.03 | 1.56 ± 0.75 | 5/5 | 0.03 |
| `quad_wind5E_baro` | wind 5 m/s, EKF2 baro height ref. | 5/5 | 14.31 ± 0.63 | 0.21 ± 0.02 | 0.25 ± 0.01 | 0.10 ± 0.06 | 0.30 ± 0.20 | 0.19 ± 0.01 | 0.33 ± 0.20 | 5/5 | 0.03 |
| `quad_sih` | PX4 SIH model (no Gazebo) | 5/5 | 24.39 ± 5.62 | 0.36 ± 0.10 | 0.42 ± 0.17 | 0.12 ± 0.03 | 0.31 ± 0.06 | 0.17 ± 0.05 | 0.34 ± 0.08 | 5/5 | 0.21 |

mean ± std over runs; '–' = not available. Cross-track and altitude errors are mean |·| after the first leg (takeoff transient excluded); true values come from the PX4 ULog ground truth (experiments/sils/groundtruth.py).

- `quad_wind5E`: not completed run05; ground truth invalid none

### Fixed-wing (fw_rectangle: 300x200 m, 30 m acceptance)

| Batch | Condition | Completed | Mission time [s] | Cross-track, estimated [m] | Cross-track, true [m] | Altitude error, estimated [m] | Altitude error, true [m] | Horiz. estimation error [m] | Vert. estimation error [m] | Truth runs used | Worst time-fit residual [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `fw_wind0` | nominal, Gazebo rc_cessna | 5/5 | 71.54 ± 0.16 | 4.73 ± 0.10 | 4.79 ± 0.11 | 1.14 ± 0.14 | 1.27 ± 0.36 | 0.35 ± 0.01 | 0.20 ± 0.10 | 5/5 | 0.09 |
| `fw_mavros` | nominal, MAVROS link | 5/5 | 71.21 ± 0.35 | 4.81 ± 0.10 | 4.89 ± 0.10 | 1.10 ± 0.33 | 0.96 ± 0.62 | 0.37 ± 0.01 | 0.31 ± 0.10 | 4/5 | 0.84 |
| `fw_inflight_wind0` | airspeed sensor off in flight | 5/5 | 104.94 ± 1.33 | 2.48 ± 0.08 | 2.62 ± 0.08 | 1.34 ± 0.07 | 1.03 ± 0.21 | 0.36 ± 0.01 | 0.29 ± 0.16 | 5/5 | 0.09 |
| `fw_inflight_wind5E` | airspeed off + wind 5 m/s towards E | 5/5 | 134.72 ± 14.92 | 3.96 ± 0.24 | 4.21 ± 0.24 | 1.73 ± 0.42 | 0.90 ± 0.41 | 0.41 ± 0.01 | 1.00 ± 0.23 | 5/5 | 0.13 |
| `fw_inflight_noise10` | airspeed off + noise x10 | 5/5 | 90.87 ± 11.41 | 3.99 ± 1.33 | 4.16 ± 1.45 | 1.39 ± 0.83 | 2.55 ± 1.87 | 0.46 ± 0.04 | 1.85 ± 0.70 | 5/5 | 0.09 |
| `fw_sih` | PX4 SIH model (0.3 kg plane) | 5/5 | 74.55 ± 0.23 | 3.29 ± 0.09 | 3.41 ± 0.12 | 3.20 ± 0.33 | 3.74 ± 0.54 | 0.19 ± 0.04 | 0.62 ± 0.13 | 5/5 | 0.30 |

mean ± std over runs; '–' = not available. Cross-track and altitude errors are mean |·| after the first leg (takeoff transient excluded); true values come from the PX4 ULog ground truth (experiments/sils/groundtruth.py).

- `fw_mavros`: not completed none; ground truth invalid run04
