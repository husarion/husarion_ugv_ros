# husarion_ugv_localization

Localization for Husarion UGV: two robot_localization EKFs following REP-105, plus GPS heading alignment that does not use the magnetometer.

| Filter | Inputs | Output | Transform |
|---|---|---|---|
| `ekf_filter` (local) | wheel odometry, IMU yaw rate | `odometry/filtered` | `odom` -> `base_link`, always continuous |
| `ekf_filter_global` | wheel odometry, IMU yaw rate, `odometry/gps` | `odometry/global` (ENU-aligned `map`) | `map` -> `odom` only with `publish_map_tf:=True` |

GPS never reaches the local filter, so `odom` -> `base_link` does not jump when the fix moves (multipath, reacquisition). `map` -> `odom` stays off by default because AMCL or SLAM usually owns it.

`gps_localization` replaces `navsat_transform`, which needs the `map` TF to remove the antenna offset and so cannot run while another node owns `map` -> `odom`:

1. While the robot drives, it collects pairs of (GPS position, local odometry position, antenna lever arm applied) from the last `max_window_s` and fits the rotation between the two tracks (2D Procrustes, works on arcs too).
2. Once the robot has covered `min_baseline_m` and the fit is consistent (`max_residual_m`, `max_yaw_stddev_deg`), it calls `localization_global/set_pose` with the ENU heading, `localization_global/enable`, and `set_pose` once more. Each pose is computed from the local odometry at the moment it is sent. The second call matters because robot_localization integrates no input while disabled: on Lynx the services took 3 s under load while the robot turned in place by 48°, and the global heading started 44° off until GPS pulled it back. Until then `ekf_filter_global` is disabled and `odometry/global` is not published. A disabled `ekf_node` still queues every measurement and never drains the queue (~33 MB/min on Lynx, enough to run the RAM out within an hour indoors), so while it waits `gps_localization` calls `localization_global/reset` every 10 s, which clears the queue (`set_pose` would too, but logs the whole pose each time).
3. After that it converts every fix into the `map` frame (`odometry/gps`), publishes `gps/filtered`, serves `fromLL`/`toLL` and latches `localization/heading_aligned`.
4. While `localization/stationary` is true (`zero_velocity_detector`), fixes are not passed on (`hold_gps_while_stationary`). On Lynx (2026-12-04) the global pose moved 1–2 m and its heading 1–2° during every stop, and in a garage the fix drifted 35 m within 2.5 min while the receiver reported a 2–4 m stddev, which no stddev gate catches.

The stock URDF has no link for the router's GNSS antenna, while the NMEA driver stamps fixes with `frame_id: gps`. Without a `base_link` -> `gps` transform `gps_localization` warns once and treats the antenna as if it were at the robot origin, so the position is off by the antenna's horizontal offset.

The heading is aligned once per start. Restarting the global filter (`localization_global/reset`) needs a restart of `gps_localization` as well.

## Launch files

- `localization.launch.yaml`: both filters, `zero_velocity_detector`, `gps_localization` and, with `gps:=auto` outside simulation, the NMEA driver.
- `nmea_navsat.launch.yaml`: the NMEA driver that receives the router's GNSS sentences over UDP.

## Configuration files

- [`local_localization.yaml`](./config/local_localization.yaml): `ekf_filter`, wheel encoders and IMU yaw rate.
- [`global_localization.yaml`](./config/global_localization.yaml): `ekf_filter_global` and `gps_localization`.
- [`fuse_global_localization.yaml`](./config/fuse_global_localization.yaml): `fuse_global` (`global_estimator:=fuse`).
- [`nmea_navsat.yaml`](./config/nmea_navsat.yaml): NMEA driver parameters.

`gps_localization` and `zero_velocity_detector` parameters are defined in [`gps_localization_parameters.yaml`](./src/gps_localization_parameters.yaml) and [`zero_velocity_detector_parameters.yaml`](./src/zero_velocity_detector_parameters.yaml).

## IMU heading and the magnetometer

Do not use the stock IMU magnetometer as a heading source. The IMU sits inside the chassis next to the drive motors, and the rotor magnets dominate the field it measures.

Bench test on Lynx (2026-12-02, wheels in the air, Madgwick in stateless mode, so yaw came straight from accelerometer + magnetometer):

- With the wheels turning, the yaw read from the magnetometer swings by up to ±40° even at 0.05 m/s and at low torque. The disturbance repeats 60.2 times per wheel revolution, which is 2 × the 30.08 gear ratio: it follows the rotor angle, not the motor current.
- With the motors stopped, the yaw offset stays wherever the rotors stopped: −10° to +20° in the same test. Using the magnetometer only while standing still or at low current would not remove it.
- The gyroscope z bias was 0.004–0.013 °/s (about 15–45 °/h), so heading from the gyro alone drifts and needs an external correction (GPS).

Panther uses the same motors and gear ratio, so the mechanism is the same, but its IMU placement differs and the amplitude has not been measured. The fusion design does not depend on it, because it does not use the magnetometer on either robot. Measure on Panther before enabling `use_mag` there.

## Gyro bias at rest and the zero-velocity update

`zero_velocity_detector` publishes `localization/zero_velocity` (zero twist, variance 1e-8, 50 Hz) while the wheels are still and the gyro yaw rate averaged over 0.5 s stays below 0.02 rad/s. Both filters fuse it as `twist0`, so they stop integrating the gyro bias into the heading while the robot stands.

Why (Lynx, 2026-12-03, indoor floor, bags replayed through the filters):

- On stands the gyro z bias was about 1 °/h. Standing on the floor with the e-stop released and the motors holding position, the gyro read a steady −35 to −180 °/h after every stop, for as long as the robot stood. It is a bias, not the chassis settling: it does not decay and its sign does not depend on the previous motion. On 2026-12-04, standing on the floor a few minutes after a reboot with the e-stop latched (motors unpowered), it was −36 °/h, so the motors are not the main cause; floor contact or IMU warm-up are more likely. Measure bias on the floor, not on stands.
- Without the update, `odometry/filtered` turned by the integral of that bias during stops. Test F (12 × 360° in place, robot aligned to a taped line at the start and end of each set): end-of-run heading error 1.65° without it, 0.28° with it at 10 Hz / 1e-6, 0.08° at 50 Hz / 1e-8.
- The filters also fuse the 100 Hz gyro, so a weak update only partly cancels the bias: over 128 s at rest (−1.27° of raw gyro drift) the heading moved 0.28° at 10 Hz / 1e-6 and 0.03° at 50 Hz / 1e-8. In-place turn accuracy in test F did not change.
- The 0.02 rad/s gyro gate keeps the update off when the robot is rotated with the wheels locked (pushed, slipping); stale wheel or IMU data also turn it off.
- There is no launch switch. To turn the update off (for example on a platform that turns slower than the gyro gate while the wheels stand), remove `twist0` from the configuration files.

## Experimental: fuse as the global estimator

`global_estimator:=fuse` replaces `ekf_filter_global` with a fuse fixed-lag smoother ([`fuse_global_localization.yaml`](./config/fuse_global_localization.yaml)). It needs the fuse packages, which are not a dependency of this package. `gps_localization` still aligns the heading and then publishes the pose on `localization_global/initial_pose` instead of calling `set_pose`/`enable`; afterwards the graph keeps refining the heading from GPS.

Synthetic 400 s drive (sensor errors from the Lynx measurements, a 12 s multipath episode of 8 m reported as good, a drive into a building), compared with the EKF: max heading error 4.9° vs 7.5°, max position error 2.5 m vs 4.5 m (both at the multipath episode), median heading error 2.0° vs 1.8°, and a worse result indoors (0.4 m / 3.2° vs 0.05 m / 0.8°). It costs about half a laptop core in real time against 5 % for an EKF, so measure it on the robot before relying on it. Keep `predict_to_current_time` off: with a slow optimization it extrapolates a stale yaw rate and overshoots by up to 25° for about a second after a turn.

Lynx field bag (2026-12-04, 26 min, paving stones), replayed at 2× against `ekf_filter_global`: heading minus GPS course on four straights RMS 3.9° vs 1.7° (max 6.5° vs 3.1°), heading change during a 4 min stop +0.5° vs −0.05°, in a garage where the GPS drifted +4.2° vs +2.8°. It used about 44 % of a laptop core against 12 % for the EKF and publishes at 10 Hz instead of 30 Hz. Stiffening the yaw process noise to the EKF's value made the garage worse (+28°).

## GNSS from the RUTX11 router

Static test on Lynx (2026-12-02, 20 min, antenna outdoors next to a building wall, so part of the sky was blocked and multipath likely):

- The router forwards NMEA over UDP to `10.15.20.2:5000` at 1 Hz (GGA, RMC, VTG, GSA, GSV, GNS). Teltonika's default forwarding interval is 5 s, so check the router setting on other robots.
- Autonomous fix only (GGA quality 1, no SBAS/RTK), 2D fix mode for the whole run, 5–10 satellites, HDOP 0.6 median.
- Scatter around the mean: CEP50 2.7 m, CEP95 4.4 m, max 4.8 m. The error was elongated (std 2.8 m east–west, 0.8 m north–south), most likely from the wall.
- The error is a slow random walk, not white noise: fix-to-fix jumps are about 1 cm, and the apparent displacement of the parked robot grows with the time window (median / p95): 0.27 / 1.2 m over 30 s, 0.53 / 1.7 m over 60 s, 2.0 / 4.3 m over 300 s. At rest the receiver reports exactly 0 m/s and a frozen course over ground.
- `nmea_navsat_driver` sets the fix σ to HDOP × 4 m (≈ 2.4 m here), which matches the measured static scatter.

What this means for fusion: displacement over a short drive is far more accurate than the absolute position, so heading can be aligned from a drive of about 30 s (a 30 m baseline gives roughly 0.5° median / 2.3° p95 from the static error alone). Because the error is time-correlated, the EKF must not treat consecutive fixes as independent: keep the measurement σ at metre level. The receiver's smoothing and static hold can behave differently while moving, so confirm with a driving test.
