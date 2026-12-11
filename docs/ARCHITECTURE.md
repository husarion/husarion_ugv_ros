# Architecture

How the nodes of the Husarion UGV driver work together on the physical robot. Exact topic and service types are listed in [ROS_API.md](../ROS_API.md), and each package README describes its own nodes. The diagrams leave out the standard ROS topics (`/tf`, `diagnostics`, `robot_description`) and the `controller_manager/*` services.

## Driving the robot

```mermaid
flowchart LR
  gamepad["joy_node + joy2twist_node<br/>(gamepad)"]
  user["Your software<br/>(navigation, scripts)"]

  subgraph cm["controller_manager (ros2_control)"]
    mux["twist_mux_controller"]
    drive["drive_controller"]
    hw["hardware_controller<br/>(PantherSystem / LynxSystem)"]
    jsb["joint_state_broadcaster"]
    imu["imu_broadcaster"]
  end

  roboteq[["Roboteq motor controllers"]]
  board[["Safety board and GPIO"]]
  ekf["ekf_filter<br/>(husarion_ugv_localization)"]
  rsp["robot_state_publisher"]

  gamepad -- "manual/cmd_vel" --> mux
  user -- "autonomous/cmd_vel<br/>cmd_vel" --> mux
  mux -- "highest priority source" --> drive
  drive -- "wheel speeds" --> hw
  hw <-- "CAN bus" --> roboteq
  hw <-- "GPIO" --> board
  drive -- "odometry/wheels" --> ekf
  imu -- "imu/data" --> ekf
  jsb -- "joint_states" --> rsp
```

Velocity commands go through `twist_mux_controller`, which forwards the source with the highest priority (`manual/cmd_vel` 100, `autonomous/cmd_vel` 10, `cmd_vel` 1, set in `husarion_ugv_controller/config/WH0x_controller.yaml`) and reports it on `twist_mux_controller/source`. `drive_controller` turns it into wheel speeds, which `hardware_controller` sends to the motor controllers over CAN. The IMU is read by a separate ros2_control sensor plugin (`PhidgetImuSensor`).

## Power, safety and lights

```mermaid
flowchart LR
  hw["hardware_controller"]
  battery["battery_driver"]
  monitor["system_monitor"]
  safety["safety_manager"]
  lightsm["lights_manager"]
  lightsc["lights_controller"]
  lightsd["lights_driver"]
  leds[["Bumper LEDs"]]

  hw -- "hardware/io_state<br/>hardware/robot_driver_state" --> battery
  battery -- "battery/protection" --> hw
  battery -- "battery/battery_status<br/>battery/protection" --> safety
  battery -- "battery/battery_status<br/>battery/protection" --> lightsm
  hw -- "hardware/e_stop<br/>hardware/io_state<br/>hardware/robot_driver_state" --> safety
  hw -- "hardware/e_stop" --> lightsm
  monitor -- "system_status" --> safety
  safety -. "hardware/e_stop_trigger<br/>hardware/aux_power_enable<br/>hardware/fan_enable" .-> hw
  lightsm -. "lights/set_animation" .-> lightsc
  lightsc -- "lights/channel_1_frame<br/>lights/channel_2_frame" --> lightsd
  lightsd -. "hardware/led_control_enable" .-> hw
  lightsd -- "SPI" --> leds
```

Solid arrows are topics, dashed arrows are service calls. `battery_driver` reads the battery through the ADC on the power board, or falls back to the motor controllers' `hardware/robot_driver_state` (see [husarion_ugv_battery](../husarion_ugv_battery/README.md#battery-data-source)). `safety_manager` cools the robot and stops or shuts it down on dangerous battery states, and `lights_manager` picks the animation for the current robot state. Both run behavior trees, see [husarion_ugv_manager](../husarion_ugv_manager/CONFIGURATION.md#behaviortree). The lights pipeline is described in [husarion_ugv_lights](../husarion_ugv_lights/README.md#how-a-frame-reaches-the-leds).

In simulation `battery_driver`, `system_monitor`, `safety_manager` and `lights_driver` do not run: the Gazebo plugins replace the hardware, and the frames go to the simulated LED strips through the ROS-Gazebo bridge.

## Battery undervoltage protection (UVP)

What each node does when the battery voltage drops to the UVP threshold, with the default `STOP` mode and the reactions on. The thresholds and settings are described in [husarion_ugv_battery](../husarion_ugv_battery/README.md#battery-undervoltage-protection-uvp), the reactions in detail in [husarion_ugv_manager](../husarion_ugv_manager/CONFIGURATION.md#battery-undervoltage-protection-uvp).

```mermaid
sequenceDiagram
  participant B as battery_driver
  participant H as hardware_controller
  participant S as safety_manager
  participant L as lights_manager
  actor O as Operator

  B->>H: battery/protection: UVP
  B->>S: battery/protection: UVP
  B->>L: battery/protection: UVP
  H->>H: latch the e-stop
  S->>H: hardware/aux_power_enable false (only with uvp.aux_off_at_trip)
  S->>S: start the stop timeout T (STOP_TIMEOUT_MIN, 5 min)
  L->>L: CRITICAL_BATTERY animation
  O->>H: hardware/e_stop_reset (usual checks)
  H->>H: release the e-stop, open the drive window (DRIVE_WINDOWS 1, DRIVE_WINDOW_S 300 s)
  L->>L: UVP_DRIVE_WINDOW countdown
  alt drive window ends, windows left
    H->>H: latch the e-stop again
    L->>L: clear the countdown
  else last drive window ends without a charger
    H->>H: latch the e-stop again, a later release is latched at once
    S->>S: UVP shutdown: user computers, AUX power off, Shutdown tree
  else charger connected
    S->>S: hold the shutdown and cancel T
    B->>B: clear UVP once charging and the voltage is above threshold + 0.5 V
  else T runs out without charging, no window open
    S->>S: UVP shutdown: user computers, AUX power off, Shutdown tree
  end
```

The protection never releases the e-stop by itself: each release goes through `hardware/e_stop_reset` and its [checks](../husarion_ugv_hardware_interfaces/README.md#e-stop), and the first release while UVP is latched opens the drive window. T, the window and the number of windows are constants of `BatteryProtection.msg`, not parameters. A window that is open at T runs to its end. A connected charger holds the shutdown from its first read. The CRITICAL_BATTERY animation already starts at the CHARGE_ASAP threshold, `uvp.charge_asap_offset_v` (1.3 V) above the UVP threshold (32.5 V by default), and gives way to the charging animation while the battery charges.

- **`SHUTDOWN` mode**: no e-stop and no drive window. `safety_manager` shuts the robot down once it has not charged for 10 s after the trip.
- **`uvp.reactions_enabled: false`**: none of the reactions above happen. `battery/protection` is still published and the diagnostics show a permanent WARN.
- **Robot whose battery data comes from the motor controllers** (no ADC): charging cannot be detected, so the reactions are always off.
