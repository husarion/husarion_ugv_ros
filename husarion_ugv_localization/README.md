# husarion_ugv_localization

The package is responsible for activating mods responsible for fusion of data related to the robot's location.

## Launch files

This package contains:

- `localization.launch.yaml`: Responsible for activating EKF filtration along with the necessary dependencies needed to operate GPS.
- `nmea_navsat.launch.yaml`: Responsible for launching the NMEA NavSat driver node.

## Nodes

- `zero_velocity_detector`: zero-velocity update for the EKF, see below. Parameters: [`zero_velocity_detector_parameters.yaml`](./src/zero_velocity_detector_parameters.yaml).

## Configuration Files

- [`enu_localization.yaml`](./config/enu_localization.yaml): configures data fusion for `ekf_filter` and `navsat_transform` nodes, using **wheel encoders** and **IMU**. Orientation follows East-North-Up (ENU) coordinates.
- [`enu_localization_with_gps.yaml`](./config/enu_localization_with_gps.yaml): configures data fusion for `ekf_filter` and `navsat_transform` nodes, using **wheel encoders**, **IMU**, and **GPS**. Orientation follows East-North-Up (ENU) coordinates.
- [`nmea_navsat.yaml`](./config/nmea_navsat.yaml): contains parameters for NMEA NavSat driver node.
- [`relative_localization.yaml`](./config/relative_localization.yaml): configures data fusion for `ekf_filter` and `navsat_transform` nodes, using **wheel encoders**, **IMU**. The initial orientation is always 0 in relative mode.
- [`relative_localization_with_gps.yaml`](./config/relative_localization_with_gps.yaml): configures data fusion for `ekf_filter` and `navsat_transform` nodes, using **wheel encoders**, **IMU**, and **GPS**. The initial orientation is always 0 in relative mode.

## Gyro bias at rest and the zero-velocity update

`zero_velocity_detector` publishes `localization/zero_velocity` (zero twist, variance 1e-8, 50 Hz) while the wheels are still and the gyro yaw rate averaged over 0.5 s stays below 0.02 rad/s. `ekf_filter` fuses it as `twist0` (all four configurations), so it stops integrating the gyro bias into the heading while the robot stands.

Why (Lynx, 2026-12-03, indoor floor, bags replayed through the filters):

- On stands the gyro z bias was about 1 °/h. Standing on the floor with the e-stop released and the motors holding position, the gyro read a steady −35 to −180 °/h after every stop, for as long as the robot stood. It is a bias, not the chassis settling: it does not decay and its sign does not depend on the previous motion. On 2026-12-04, standing on the floor a few minutes after a reboot with the e-stop latched (motors unpowered), it was −36 °/h, so the motors are not the main cause; floor contact or IMU warm-up are more likely. Measure bias on the floor, not on stands.
- Without the update, the filtered heading turned by the integral of that bias during stops. Test F (12 × 360° in place, robot aligned to a taped line at the start and end of each set): end-of-run heading error 1.65° without it, 0.28° with it at 10 Hz / 1e-6, 0.08° at 50 Hz / 1e-8.
- The filters also fuse the 100 Hz gyro, so a weak update only partly cancels the bias: over 128 s at rest (−1.27° of raw gyro drift) the heading moved 0.28° at 10 Hz / 1e-6 and 0.03° at 50 Hz / 1e-8. In-place turn accuracy in test F did not change.
- The 0.02 rad/s gyro gate keeps the update off when the robot is rotated with the wheels locked (pushed, slipping); stale wheel or IMU data also turn it off.
