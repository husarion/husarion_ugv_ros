# husarion_ugv_msgs

Custom ROS messages and services of the Husarion UGV driver, used on Panther and Lynx. Where each one is published or served is listed in [ROS_API.md](../ROS_API.md).

## Messages

- [`BatteryProtection`](./msg/BatteryProtection.msg): battery undervoltage protection state and its reaction settings, on `battery/protection`.
- [`ChargingStatus`](./msg/ChargingStatus.msg): charging state, charging currents and charger type, on `battery/charging_status`.
- [`DriverState`](./msg/DriverState.msg): voltage, current, temperatures, fault flags and communication errors of one motor controller.
- [`DriverStateNamed`](./msg/DriverStateNamed.msg): `DriverState` with the motor controller's name (`default` on Lynx, `front` and `rear` on Panther).
- [`FaultFlag`](./msg/FaultFlag.msg), [`RuntimeError`](./msg/RuntimeError.msg), [`ScriptFlag`](./msg/ScriptFlag.msg): Roboteq fault, per-motor runtime and script flags.
- [`IOState`](./msg/IOState.msg): state of the IO lines (AUX power, charger, fan, LED control, power button, ...), on `hardware/io_state`.
- [`LEDAnimation`](./msg/LEDAnimation.msg): animation ID with an optional parameter, plus the IDs of the default animations as constants.
- [`LEDOutputState`](./msg/LEDOutputState.msg): state of the physical LED output, on `lights/output_state`.
- [`RobotDriverState`](./msg/RobotDriverState.msg): all motor controllers and the CAN communication errors, on `hardware/robot_driver_state`.
- [`SystemStatus`](./msg/SystemStatus.msg): CPU, RAM and disk usage and the CPU temperature of the Built-in Computer, on `system_status`.
- [`LEDAnimationQueue`](./msg/LEDAnimationQueue.msg), [`LEDImageAnimation`](./msg/LEDImageAnimation.msg): not used by the driver nodes at the moment.

## Services

- [`SetLEDAnimation`](./srv/SetLEDAnimation.srv): set an animation by ID, on `lights/set_animation`.
- [`SetLEDBrightness`](./srv/SetLEDBrightness.srv): set the global LED brightness, on `lights/set_brightness`.
- [`SetLEDImageAnimation`](./srv/SetLEDImageAnimation.srv): not used by the driver nodes at the moment.
