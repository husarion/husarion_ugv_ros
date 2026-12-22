# husarion_ugv_battery

The package containing nodes monitoring and publishing the internal battery state of the Husarion UGV.

## Launch Files

This package contains:

- `battery.launch.yaml`: Responsible for activating battery node, which dealing with reading and publishing battery data.

## Configuration Files

- [`battery_parameters.yaml`](./src/battery_parameters.yaml): Defines parameters for `battery_driver_node`.
- [`battery.yaml`](./config/battery.yaml): Contains parameters for `battery_driver_node`.

## ROS Nodes

### battery_driver_node

Publishes the battery state, read from the ADC on the power board or, when that is not available, from the motor controllers. See [Battery data source](#battery-data-source).

#### Battery data source

The node picks the source once, at its first timer tick, and keeps it until it restarts.

```mermaid
flowchart TD
  start(["Node starts"]) --> adc{"ADC devices adc.device0 and<br/>adc.device1 found and readable?"}
  adc -- yes --> second{"Second battery detected<br/>(its thermistor reads a temperature)?"}
  second -- yes --> dual["Two batteries from the ADC<br/>battery_1 and battery_2 raw topics"]
  second -- no --> single["One battery from the ADC<br/>battery_1 raw topic"]
  adc -- no --> roboteq["One battery from the motor controllers<br/>(voltage and current in hardware/robot_driver_state)"]
  dual --> uvp["Undervoltage protection<br/>detects and reacts"]
  single --> uvp
  roboteq --> uvpd["Undervoltage protection detects and<br/>reports only (wired charging cannot be detected)"]
```

Every mode publishes `battery/battery_status`, `battery/charging_status` and `_battery/battery_1_status_raw`; only the dual mode publishes `_battery/battery_2_status_raw`. In the motor controller mode a `hardware/robot_driver_state` message older than `roboteq.driver_state_timeout` counts as no data, and after `battery_timeout` without data the node publishes an unknown battery state.

#### Wired and wireless charging

The wired charger is seen through `charger_connected` in `hardware/io_state` (the power board's charger input). The ADC mode reports CHARGING while it draws current, or the voltage reads above 41.2 V, and NOT_CHARGING when it is connected but idle. The motor controller mode cannot see the wired charger.

The WiBotic wireless charger feeds the battery charging circuit through its own input, which `CHRG_SENSE` does not see, but the ADC charge shunt does (4.6 A on a Lynx on the station, 0.02 A noise off it). So in the ADC mode a charge current of at least 0.5 A without the wired charger is wireless charging, until it falls below 0.2 A; it needs no CAN data. The charge current average restarts when the wired charger is unplugged, so its last readings do not count as wireless charging.

The wireless charger is also seen through `wibotic_info`, published by `wibotic_connector_can` when the charger's CAN adapter is connected (`wireless_charger.enable`), which also covers the motor controller mode. From it the robot charges wirelessly while the data is fresher than `wireless_charger.timeout` and `i_charger` reaches `wireless_charger.charging_current_threshold`; it stops counting below half of it, so the current tapering at the end of a charge does not flicker the status. Freshness is the receipt time on this node's clock, not the message stamp. Either way, wireless charging reports as CHARGING (FULL at 100 %) in every mode, `charger_type` WIRELESS, and holds the undervoltage protection like the wired charger. When the ADC charge shunt does not see the wireless charger's current, `battery/charging_status` `current` is the charger's own measurement, while `current_battery_1/2` stay as measured. An idle wireless charger (no current) reads as DISCHARGING, also with the robot on the station: once a wireless charge ends, the status is DISCHARGING, not FULL, and FULL shows only while the current still flows at 100 %. The robot cannot tell it stands on an idle station: `v_rect` is about 35 V while charging, but 0.2 V both off the station and on it with the charger disabled (Lynx, 2026-12-22).

With both chargers at once `charger_type` is WIRED and, when `wibotic_info` is received, the "Battery status" diagnostic task is an ERROR (the ADC detection is off while the wired charger is connected): they feed the same charging input, which can blow the battery fuse. The e-stop reset is refused only on the wired charger, so a robot can leave the wireless dock after an e-stop.

#### Publishes

- `_battery/battery_1_status_raw` [*sensor_msgs/BatteryState*]: First battery raw state.
- `_battery/battery_2_status_raw` [*sensor_msgs/BatteryState*]: Second battery raw state. Published if second battery detected.
- `battery/battery_status` [*sensor_msgs/BatteryState*]: Mean values of both batteries if robot has two batteries. Otherwise, the state of the single battery will be published.
- `battery/charging_status` [*husarion_ugv_msgs/ChargingStatus*]: Battery charging status.
- `battery/protection` [*husarion_ugv_msgs/BatteryProtection*]: Battery undervoltage protection state, see [Battery undervoltage protection](#battery-undervoltage-protection-uvp). Only with `uvp.enable`.
- `diagnostics` [*diagnostic_msgs/DiagnosticArray*]: Battery diagnostic messages.

#### Subscribers

- `hardware/io_state` [*husarion_ugv_msgs/IOState*]: Current state of IO.
- `hardware/robot_driver_state` [*husarion_ugv_msgs/RobotDriverState*]: Current motor controllers' state and error flags. Subscribed if using Roboteq motor controllers data.
- `wibotic_info` [*wibotic_msgs/WiboticInfo*]: WiBotic wireless charger data. Subscribed with `wireless_charger.enable`.

#### Parameters

- `adc.device0` [*string*, default: **/sys/bus/iio/devices/iio:device0**]: ADC number 0 IIO device.
- `adc.device1` [*string*, default: **/sys/bus/iio/devices/iio:device1**]: ADC number 1 IIO device.
- `adc.ma_window_len.charge` [*int*, default: **10**]: Window length of a moving average, used to smooth out battery charge readings.
- `adc.ma_window_len.temp` [*int*, default: **10**]: Window length of a moving average, used to smooth out battery temperature readings.
- `battery_timeout` [*float*, default: **2.0**]: Specifies the timeout in seconds. If the node fails to read battery data exceeding this duration, the node will publish an unknown battery state.
- `ma_window_len.voltage` [*int*, default: **10**]: Window length of a moving average, used to smooth out battery voltage readings.
- `ma_window_len.current` [*int*, default: **10**]: Window length of a moving average, used to smooth out battery current readings.
- `roboteq.driver_state_timeout` [*float*, default: **0.2**]: Specifies timeout in seconds after which driver state messages will be considered old. Used only when the battery data comes from the motor controllers.
- `low_battery_percentage` [*float*, default: **0.2**]: Battery percentage, from 0 to 1, below which the battery status diagnostic warns. The default matches `battery.percent.threshold.low` of the lights manager, a separate parameter that has to be changed with it.
- `uvp.*`: Battery undervoltage protection, see below.
- `wireless_charger.charging_current_threshold` [*float*, default: **0.1**]: Wireless charger current in amperes at which charging starts. Charging stops below half of it.
- `wireless_charger.enable` [*bool*, default: **True**]: Read the WiBotic wireless charger data on `wibotic_info`. Without a publisher nothing changes.
- `wireless_charger.timeout` [*float*, default: **3.0**]: Timeout in seconds after which the wireless charger data is ignored.

## Battery undervoltage protection (UVP)

The protection makes the robot react before the battery's own BMS cuts the power. The reactions of the other nodes are drawn in [Architecture](../docs/ARCHITECTURE.md#battery-undervoltage-protection-uvp). It is on by default (`uvp.enable`); the hardware system's e-stop guard is turned on by the robot description.

The battery driver owns the detection and every setting. Each battery is watched on its raw voltage (no moving average). Two thresholds trip after 10 consecutive valid reads below them:

- **CHARGE_ASAP** at the UVP threshold + `uvp.charge_asap_offset_v` (33.8 V by default): the low-battery warning. A WARN in the diagnostics and the CRITICAL_BATTERY animation, no limit on driving. Clears when the battery charges.
- **UVP** at the UVP threshold: in `STOP` mode the hardware system latches the e-stop. After one e-stop reset the robot may drive for 5 min to reach a charger, then the e-stop latches again; a further release latches it at once, and the robot shuts down when that window ends without charging. Without a reset, the robot shuts down 5 min after the trip without charging. UVP stays latched until the battery charges with its raw voltage at least 0.5 V above the threshold, or the robot reboots. With `uvp.latch_path` set, a restart of the battery driver does not clear it either.

A read is valid when the voltage is between 20 and 50 V and the battery's thermistor reads a temperature - a missing or disconnected pack never trips the protection. With no valid read for longer than `battery_timeout` the diagnostics report the protection as blind. On a Panther each battery is watched on its own and the robot state is the worse of the two. The charging status counts after it held for 5 s.

The UVP threshold is the `robot.battery.uvp_threshold_v` key of the raw HAT EEPROM YAML at `uvp.hat_eeprom_path`, or 32.5 V. Only the raw EEPROM is read, never a copy of it on disk: the threshold is a per-robot safety limit, and a writable copy could change it unnoticed.

`uvp.reactions_enabled` set to false turns every reaction off; the detection, the topic and a permanent WARN stay. The removed `uvp.stop_timeout_min` set to **998** does the same, kept for compatibility with existing configurations. On a robot whose battery data comes from the motor controllers (no ADC), the wired charging cannot be detected, so the protection only detects and reports, also when the wireless charger is reported. The battery dead shutdown below 30 V is not part of the protection and stays active in every case. The settings for the shutdown and the AUX power are carried on the topic for the managers.

The values that decide how early the protection trips, how easily it clears and how long a robot drives or waits on an empty battery are fixed, not parameters:

| Value | Fixed at |
|---|---|
| Consecutive valid reads below a threshold that trip it | 10 |
| Voltage above the UVP threshold needed, while charging, to clear UVP | 0.5 V |
| Charging debounce | 5 s |
| T, minutes without charging before the shutdown in `STOP` mode | 5 min (`BatteryProtection.STOP_TIMEOUT_MIN`) |
| Drive window after an e-stop reset while UVP is latched | 300 s (`BatteryProtection.DRIVE_WINDOW_S`) |
| Drive windows per trip | 1 (`BatteryProtection.DRIVE_WINDOWS`) |
| Battery dead voltage | 30 V |

The removed parameters `uvp.threshold_v`, `uvp.consecutive_samples`, `uvp.clear_hysteresis_v`, `uvp.stop_timeout_min`, `uvp.drive_window_s`, `uvp.drive_windows`, `uvp.charging_debounce_s` and `dead_battery_v` are ignored when set, with an ERROR in the "Battery protection" diagnostic task, except `uvp.stop_timeout_min: 998`, which still turns the reactions off with a WARN.

The parameters are read once at start and are read-only. A value outside its range is an ERROR in the "Battery protection" diagnostic task and is replaced by the default - never a reason for the node to stop. The node logs the thresholds, the mode and the drive window at start.

- `uvp.enable` [*bool*, default: **true**]: Enables the protection.
- `uvp.reactions_enabled` [*bool*, default: **true**]: False keeps the detection and its reporting but turns every reaction off.
- `uvp.charge_asap_offset_v` [*float*, default: **1.3**]: CHARGE_ASAP threshold above the UVP threshold, 0.2-3.0 V.
- `uvp.mode` [*string*, default: **STOP**]: `STOP` or `SHUTDOWN`.
- `uvp.aux_off_at_trip` [*bool*, default: **false**]: Turn the AUX power off at the trip in `STOP` mode. The battery driver only publishes the setting; the safety manager of `husarion_ugv_manager` switches the AUX power off. Without the safety manager nothing does.
- `uvp.shutdown_hosts_timeout_s` [*float*, default: **10**]: Upper bound of the wait for each user computer in the UVP shutdown, 1-30 s.
- `uvp.hat_eeprom_path` [*string*, default: **/proc/device-tree/hat/custom_0**]: Raw HAT EEPROM YAML. The container must be able to read it.
- `uvp.latch_path` [*string*, default: **""**]: File that keeps the UVP latch across driver restarts. It holds only within the boot it was written in. Empty keeps the latch in memory only, and the node logs a WARN at start.

The protection does not run in simulation, which has no battery driver.
