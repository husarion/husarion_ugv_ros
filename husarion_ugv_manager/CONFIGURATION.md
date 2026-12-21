# husarion_ugv_manager

## Shutdown Behavior

For more information regarding shutdown behavior, refer to `ShutdownHostsFromFile` BT node in the [Actions](#actions) section. An example of a shutdown hosts YAML file can be found below.

``` yaml
# My shutdown_hosts.yaml
hosts:
  # Intel NUC, user computer
  - ip: 10.15.20.3
    port: 3003
  # Universal robots UR5
  - ip: 10.15.20.4
    port: 3003
  # My device that requires very long shutdown sequence
  - ip: 10.15.20.12
    port: 3003
    secret: password123
    timeout: 40
```

> [!IMPORTANT]
>
> To allow your computer to be safe shutdown from Built-in Computer, you need to set up a HTTP server capable of turning off your device. This can be done using snap:
>
> ``` bash
> sudo snap install husarion-shutdown
> sudo snap set husarion-shutdown config.user-computer-ip="10.15.20.12" config.password="password123"
> sudo husarion-shutdown.start
> ```

## Faults Handle

After receiving a message on the `battery/battery_status` topic, the `husarion_ugv_manager` node makes decisions regarding safety measures. For more information regarding the power supply status, please refer to the [BatteryState](https://docs.ros2.org/latest/api/sensor_msgs/msg/BatteryState.html) message definition and [adc_battery.cpp](../husarion_ugv_battery/src/battery/adc_battery.cpp) implementation.

| Power Supply Health | Procedure                                                                                                                                                                                                                     |
| ------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| GOOD                | -                                                                                                                                                                                                                             |
| UNKNOWN             | -                                                                                                                                                                                                                             |
| OVERHEAT            | 1. Turn on the fan. <br/> 2. If the Battery temperature is higher than 55.0 **[&deg;C]**, trigger an emergency stop and turn off AUX. <br/> 3. If the Battery temperature is higher than 62.0 **[&deg;C]**, shutdown the robot. <br/> 4. Display an error animation while the battery is charging. |
| DEAD                | Shutdown the robot.                                                                                                                                                                                                           |
| OVERVOLTAGE         | Initiate an emergency stop.                                                                                                                                                                                                   |
| COLD                | -                                                                                                                                                                                                                             |

> [!NOTE]
>
> 1. The fan exhibits a form of hysteresis, allowing it to be turned off after a delay of at least 60 seconds.
> 2. Once the Panther ROS stack initializes, the fan activates and operates for a duration of approximately 60 seconds.

## Battery Undervoltage Protection (UVP)

The battery undervoltage protection makes the robot react before the battery's BMS cuts the power. It is on by default. The battery driver detects it and owns every setting - see [husarion_ugv_battery](../husarion_ugv_battery/README.md#battery-undervoltage-protection-uvp) for the thresholds, the detection and the parameters. The reactions are split so that each works on its own. A sequence diagram of who reacts when is in [Architecture](../docs/ARCHITECTURE.md#battery-undervoltage-protection-uvp).

| Part | Reaction |
| ---- | -------- |
| Hardware system (`ros2_control`) | In `STOP` mode latches the e-stop at the UVP trip and holds it. Works with `disable_manager:=true`. |
| Safety manager | Optional AUX power off at the trip, the drive window count, the stop timeout T and the UVP shutdown. |
| Lights manager | The CRITICAL_BATTERY animation from the CHARGE_ASAP threshold on, unless the battery charges, and the UVP_DRIVE_WINDOW countdown. |

**STOP mode** (default): at the UVP trip the e-stop latches. The e-stop can be reset with `hardware/e_stop_reset` as usual, with all its checks - the protection never releases it itself. Whenever the e-stop is released while UVP is latched, whatever released it, a drive window of 300 s (`BatteryProtection.DRIVE_WINDOW_S`) opens so the robot can reach a charger, and at its end the e-stop latches again. Only the first release of a trip (`DRIVE_WINDOWS`, 1) opens a window; a later release latches the e-stop at once. When that window ends without charging, the robot shuts down; once the robot charged during or after it, the shutdown waits for T instead. If the robot does not charge within T (`STOP_TIMEOUT_MIN`, 5 min) from the trip, it shuts down too, but a window that is open at T runs to its end first. A connected charger holds both shutdowns from its first read, before the battery driver's 5 s charging debounce passed, so a robot that reaches the charger in the last seconds of its last window does not shut down on it; a charger that never starts charging holds them for at most 60 s. Charging cancels T. UVP itself stays latched until the battery charges with its voltage back above the threshold plus the hysteresis, or the robot reboots. If the charging stops while UVP is still latched, a full T starts again. The battery driver counts T, from the trip or from the end of the last charge, so a restart of the safety manager neither extends nor shortens it. With `uvp.aux_off_at_trip` the AUX power goes off at the trip, as soon as the hardware system offers `hardware/aux_power_enable`, and again when the safety manager restarts while UVP is latched, also if it was switched back on in between. The AUX power is cut without a shutdown of what it feeds, so enable it only when no user computer runs from it.

**Drive window countdown.** The lights manager shows each drive window on the lights as the UVP_DRIVE_WINDOW animation: an amber bar that shrinks over the window and blinks red in its last 10 s (see [husarion_ugv_lights](../husarion_ugv_lights/CONFIGURATION.md#led-animations)). It follows the hardware system's window from what it sees on `hardware/e_stop` and `battery/protection`: the window opens at a release of the e-stop, lasts `BatteryProtection.DRIVE_WINDOW_S` (300 s), as in the hardware system, and a release inside a window that is still open keeps its end. The countdown is cleared when the e-stop latches again, UVP clears or the reactions turn off. While it shows, the battery animations of the lights tree are held off. The window is known only to the running lights manager: if it restarts during a window, no countdown is shown until the next release of the e-stop. The hardware system's window is not affected. A robot that runs with its own animations file (`animations_config_path`, or `common_dir_path`) or its own lights tree (`lights_bt_project_path`, or `common_dir_path`) needs the `UVP_DRIVE_WINDOW` entry in that file and the `_skipIf="uvp_drive_window"` of `BatteryAnimationSubtree` in that tree, if they were copied before this feature. Without the entry no countdown is shown and the lights manager warns once a minute; without the skip the battery animations can replace the countdown.

**SHUTDOWN mode**: the robot shuts down at the UVP trip, without an e-stop, once it has not charged for 10 s. While the robot charges the shutdown waits, as T does in `STOP` mode, and it follows 10 s after the charging stops with UVP still latched. A charger counts from its first read, before the battery driver's 5 s charging debounce passed, so a robot that the charger powers on does not trip and shut down in a loop, and a short drop of the charging status does not shut it down. A charger that reads connected but never charges holds the shutdown for at most 60 s, well above the 5 s charging debounce, so a broken charger contact cannot keep the robot running into the BMS cut.

**Stale data.** The protection acts on the last `battery/protection` message, and the battery driver publishes it at least once a second. When it stops, the last state holds: a latched UVP stays latched, an OK never trips. Charging no longer holds the shutdown once the data is over 3 s old, as nothing confirms it any more: T, or the 10 s of `SHUTDOWN` mode, then counts from the last message that reported charging, and the "Battery protection reaction" diagnostic task reports an ERROR. The lights manager no longer raises CRITICAL_BATTERY for the protection on stale data.

**`uvp.reactions_enabled: false`** in the battery driver's YAML turns every reaction off, on both thresholds and in both modes - no e-stop, no shutdown, no AUX power off, no CRITICAL_BATTERY animation from the protection and no UVP_DRIVE_WINDOW countdown. Detection, the `battery/protection` topic and a permanent WARN in the diagnostics stay. This is the way to turn the protection off: with `uvp.enable: false` the topic stops, and the hardware system and the safety manager report missing protection data as an ERROR. The removed `uvp.stop_timeout_min` set to 998 does the same; the value is kept for compatibility with existing configurations. On a robot whose battery data comes from the motor controllers (no ADC), charging cannot be detected, so the reactions are always off there.

The UVP shutdown sequence is: the user computers from `shutdown_hosts.yaml`, each waited for at most `uvp.shutdown_hosts_timeout_s` (10 s) or its own `timeout` if shorter, then the AUX power off, then the `Shutdown` tree of the BehaviorTree project as in any other shutdown, a custom one included, which powers the Built-in Computer off. With the shipped tree, the user computers that are already down are skipped there; one that did not shut down within the capped wait gets its own `timeout` again. While UVP is latched, every shutdown takes this sequence, including the one at a dead battery and the power button. The UVP part is built into the safety manager, so a custom `safety_bt_project_path` does not have to provide it. It needs the `shutdown_hosts_from_file_bt_node` and `call_set_bool_service_bt_node` plugins: without them only the `Shutdown` tree runs and the diagnostics report an ERROR.

> [!NOTE]
>
> The wait for the user computers in a shutdown that is not a UVP shutdown is the per-host `timeout` in [`shutdown_hosts.yaml`](./config/shutdown_hosts.yaml), 10 s in the shipped file. It is not a UVP setting.

The battery dead shutdown (battery health DEAD, below 30 V, a fixed value, for over 2 s) is not part of the protection and stays active in every mode, also with the reactions off.

**Lights.** The protection has no animation of its own. While it governs (data fresh, reactions on), CRITICAL_BATTERY follows its state alone: from the CHARGE_ASAP threshold on, whatever the Battery percentage says. `battery.percent.threshold.critical` is only a fallback for when the protection does not govern. The battery warning has one ladder: LOW_BATTERY, then CRITICAL_BATTERY. While the battery charges or is full, the charging animation takes precedence, as for any other battery state. A custom lights tree has to read the `charge_asap` blackboard entry the same way as [`lights.xml`](./behavior_trees/lights.xml) does. The lights manager checks this at start: a tree that does not read it keeps `battery.percent.threshold.critical` as its only source of CRITICAL_BATTERY, and the node logs a WARN.

### Behaviour with both EMU settings

The EMU is set with DIP switches and the software cannot read its setting. By default an e-stop puts the motor controllers into active braking.

| Mode | EMU default (e-stop = active braking) | EMU set to cut the power at an e-stop |
| ---- | ------------------------------------- | -------------------------------------- |
| STOP | The robot stops, the electronics stay on. There is time to drive to a charger after an e-stop reset, or to plug the charger in. | The power is cut at once, without a shutdown of the OS. |
| SHUTDOWN | A clean shutdown of the system. | Risk of a power cut during the shutdown: stopping the driver triggers the e-stop (the hardware system's `on_shutdown`), which with this EMU setting cuts the power. |

In both cases the robot reacts before the BMS. The settings only decide whether the OS shuts down cleanly.

## BehaviorTree

This package contains two main BehaviorTree projects. One is designed for lights handling and the other for safety and system shutdown.
For a BehaviorTree project to work correctly, it must contain a tree with correct names. The names are: `Lights` for lights BT project; `Shutdown` and `Safety` for safety BT project. Files with trees XML descriptions can be shared between projects. Each tree is provided with a set of default blackboard entries (described below), which can be used to specify the behavior of a given tree.

### Nodes

#### Actions

- `CallSetBoolService` - allows calling the standard **std_srvs/SetBool** ROS service. Provided ports are:
  - `data` [*input*, *bool*, default: **None**]: service data - **true** or **false** value.
  - `service_name` [*input*, *string*, default: **None**]: ROS service name.
- `CallSetLedAnimationService` - allows calling custom type **husarion_ugv_msgs/SetLEDAnimation** ROS service. The provided ports are:
  - `id` [*input*, *unsigned*, default: **None**]: animation ID.
  - `param` [*input*, *string*, default: **""**]: optional parameter passed to animation.
  - `repeating` [*input*, *bool*, default: **false**]: indicates if the animation should repeat.
  - `service_name` [*input*, *string*, default: **None**]: ROS service name.
- `CallTriggerService` - allows calling the standard **std_srvs/Trigger** ROS service. The provided ports are:
  - `service_name` [*input*, *string*, default: **None**]: ROS service name.
- `ShutdownHostsFromFile` - allows to shutdown devices based on a YAML file. Returns `SUCCESS` only when a YAML file is valid and the shutdown of all defined hosts was successful. Nodes are processed in a semi-parallel fashion. Every tick of the tree updates the state of a host. This allows some hosts to wait for a HTTP server response, while others are already pinged and awaiting a full shutdown. If a host is shutdown, it is no longer processed. In the case of a long timeout is used for a given host, other hosts will be processed simultaneously. The provided ports are:
  - `shutdown_hosts_file` [*input*, *string*, default: **None**]: global path to YAML file with hosts to shutdown.
  - `timeout_override` [*input*, *float*, default: **None**]: optional upper bound in **[s]** of each host's `timeout` from the file. Unset, zero or negative keeps the timeouts from the file.
- `ExecuteCommand` - allows to execute system command. Will return `SUCCESS` if command was executed successfully. The provided ports are:
  - `command` [*input*, *string*, default: **None**]: command to execute.
  - `timeout` [*input*, *float*, default: **None**]: time in **[s]** to wait for command execution. If this timeout is reached the process executing the command will be killed.
- `SignalShutdown` - signals shutdown of the robot. The provided ports are:
  - `reason` [*input*, *string*, default: **""**]: message with reason for robot to shutdown.

#### Decorators

- `TickAfterTimeout` - will skip a child until the specified time has passed. It can be used to specify the frequency at which a node or subtree is triggered. The provided ports are:
  - `timeout` [*input*, *float*, default: **None**]: time in **[s]** to wait before ticking child again.

### Trees

#### Lights

A tree responsible for scheduling animations displayed on the Bumper Lights based on the robot's system state. The diagrams below show what the default [`lights.xml`](./behavior_trees/lights.xml) does.

The tree runs three subtrees side by side on every tick (`timer_frequency`). Each one sets the animation of its own layer of the lights (see [LED Animations](../husarion_ugv_lights/CONFIGURATION.md#led-animations)), and sends an animation only when it differs from the one it set last.

```mermaid
flowchart TD
  tick(["Every tick"]) --> e1 & b0 & s1

  subgraph error["Error subtree (ERROR layer)"]
    e1{"Battery status UNKNOWN,<br/>or charging while OVERHEAT?"}
    e1 -- yes --> eA["ERROR"]
    e1 -- no --> eB["NO_ERROR"]
  end

  subgraph state["State subtree (STATE layer)"]
    s1{"E-stop latched?"}
    s1 -- yes --> sE["E_STOP"]
    s1 -- no --> s2{"Velocity source on<br/>twist_mux_controller/source?"}
    s2 -- manual --> sM["MANUAL_ACTION"]
    s2 -- autonomous --> sA["AUTONOMOUS_ACTION"]
    s2 -- "anything else" --> sR["READY"]
  end

  b0["Battery subtree (INFO layer),<br/>see the next diagram"]
```

The battery subtree in detail. The thresholds compare the moving average of the Battery percentage.

```mermaid
flowchart TD
  start(["Battery subtree"]) --> w{"UVP drive window<br/>countdown shown?"}
  w -- yes --> skip["Nothing, the countdown<br/>uses this layer"]
  w -- no --> st{"Battery status?"}
  st -- "CHARGING or FULL" --> ins["CHARGER_INSERTED once, when the<br/>charging starts (ALERT layer)"]
  ins --> full{"Rounded percentage<br/>is 100 %?"}
  full -- no --> chg["CHARGING_BATTERY with the percentage,<br/>sent again on every battery.charging_anim_step"]
  full -- yes --> done["BATTERY_CHARGED"]
  st -- "DISCHARGING or NOT_CHARGING" --> crit{"charge_asap, or below<br/>battery.percent.threshold.critical?"}
  crit -- yes --> c["CRITICAL_BATTERY"]
  crit -- no --> low{"Below<br/>battery.percent.threshold.low?"}
  low -- yes --> l["LOW_BATTERY, repeated<br/>every battery.anim_period.low"]
  low -- no --> n["BATTERY_NOMINAL"]
  st -- "UNKNOWN" --> unk["Nothing, the error<br/>subtree shows ERROR"]
```

Default blackboard entries:

- `battery_percent` [*float*, default: **None**]: moving average of the Battery percentage.
- `battery_percent_round` [*string*, default: **None**] Battery percentage rounded to a value specified with `battery.charging_anim_step` parameter and cast to string.
- `battery_health` [*unsigned*, default: **None**]: the current Battery health state.
- `battery_status` [*unsigned*, default: **None**]: the current Battery status.
- `charge_asap` [*bool*, default: **false**]: the battery undervoltage protection asks to charge (CHARGE_ASAP or UVP, reactions on, data not stale). The shipped tree then shows CRITICAL_BATTERY whatever the Battery percentage is, but only while the battery discharges: when `battery_status` is CHARGING or FULL it shows the charging animation instead. Always false with `uvp_enable` off.
- `charging_anim_percent` [*string*, default: **None**]: the charging animation Battery percentage value, cast to a string.
- `current_anim_id` [*int*, default: **-1**]: ID of currently displayed state animation.
- `current_battery_anim_id` [*int*, default: **-1**]: ID of currently displayed battery animation.
- `current_error_anim_id` [*int*, default: **-1**]: ID of currently displayed error animation.
- `e_stop_state` [*bool*, default: **None**]: state of E-stop.
- `uvp_drive_window` [*bool*, default: **false**]: the lights manager shows the UVP_DRIVE_WINDOW countdown on the battery layer. The shipped tree skips `BatteryAnimationSubtree` while it is true.

Default constant blackboard entries:

- `CRITICAL_BATTERY_THRESHOLD_PERCENT` [*float*, default: **0.1**]: refers to `battery.percent.threshold.critical` ROS parameter. Set to 0.0 while the battery undervoltage protection governs and the tree reads `charge_asap`, so only `charge_asap` raises CRITICAL_BATTERY then.
- `LOW_BATTERY_ANIM_PERIOD` [*float*, default: **30.0**]: refers to `battery.anim_period.low` ROS parameter.
- `LOW_BATTERY_THRESHOLD_PERCENT` [*float*, default: **0.2**]: refers to `battery.percent.threshold.low` ROS parameter.
- `E_STOP_ANIM_ID` [*unsigned*, value: **0**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::E_STOP`.
- `READY_ANIM_ID` [*unsigned*, value: **1**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::READY`.
- `ERROR_ANIM_ID` [*unsigned*, value: **2**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::ERROR`.
- `NO_ERROR_ANIM_ID` [*unsigned*, value: **3**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::NO_ERROR`.
- `MANUAL_ACTION_ANIM_ID` [*unsigned*, value: **4**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::MANUAL_ACTION`.
- `LOW_BATTERY_ANIM_ID` [*unsigned*, value: **5**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::LOW_BATTERY`.
- `CRITICAL_BATTERY_ANIM_ID` [*unsigned*, value: **6**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::CRITICAL_BATTERY`.
- `CHARGING_BATTERY_ANIM_ID` [*unsigned*, value: **7**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::CHARGING_BATTERY`.
- `BATTERY_CHARGED_ANIM_ID` [*unsigned*, value: **8**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::BATTERY_CHARGED`.
- `CHARGER_INSERTED_ANIM_ID` [*unsigned*, value: **9**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::CHARGER_INSERTED`.
- `BATTERY_NOMINAL_ANIM_ID` [*unsigned*, value: **10**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::BATTERY_NOMINAL`.
- `AUTONOMOUS_READY_ANIM_ID` [*unsigned*, value: **11**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::AUTONOMOUS_READY`.
- `AUTONOMOUS_ACTION_ANIM_ID` [*unsigned*, value: **12**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::AUTONOMOUS_ACTION`.
- `GOAL_ACHIEVED_ANIM_ID` [*unsigned*, value: **13**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::GOAL_ACHIEVED`.
- `BLINKER_LEFT_ANIM_ID` [*unsigned*, value: **14**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::BLINKER_LEFT`.
- `BLINKER_RIGHT_ANIM_ID` [*unsigned*, value: **15**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::BLINKER_RIGHT`.
- `GOAL_FAILED_ANIM_ID` [*unsigned*, value: **16**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::GOAL_FAILED`.
- `FLOOD_LIGHT_ANIM_ID` [*unsigned*, value: **17**]: animation ID constant obtained from `husarion_ugv_msgs::LEDAnimation::FLOOD_LIGHT`.
- `POWER_SUPPLY_STATUS_UNKNOWN` [*unsigned*, value: **0**]: power supply status constant obtained from `sensor_msgs::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN`.
- `POWER_SUPPLY_STATUS_CHARGING` [*unsigned*, value: **1**]: power supply status constant obtained from `sensor_msgs::BatteryState::POWER_SUPPLY_STATUS_CHARGING`.
- `POWER_SUPPLY_STATUS_DISCHARGING` [*unsigned*, value: **2**]: power supply status constant obtained from `sensor_msgs::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING`.
- `POWER_SUPPLY_STATUS_NOT_CHARGING` [*unsigned*, value: **3**]: power supply status constant obtained from `sensor_msgs::BatteryState::POWER_SUPPLY_STATUS_NOT_CHARGING`.
- `POWER_SUPPLY_STATUS_FULL` [*unsigned*, value: **4**]: power supply status constant obtained from `sensor_msgs::BatteryState::POWER_SUPPLY_STATUS_FULL`.
- `POWER_SUPPLY_HEALTH_OVERHEAT` [*unsigned*, value: **2**]: power supply health constant obtained from `sensor_msgs::BatteryState::POWER_SUPPLY_HEALTH_OVERHEAT`.

### Safety

A tree responsible for monitoring the robot's state and handling safety measures, such as cooling the robot in case of high Built-in Computer's CPU or Battery temperatures.

The battery checks of the default [`safety.xml`](./behavior_trees/safety.xml), on every tick (`timer_frequency`). "Shut down the robot" sets `signal_shutdown`, after which the node runs the [Shutdown](#shutdown) tree.

```mermaid
flowchart TD
  tick(["Every tick"]) --> oh{"Battery health<br/>OVERHEAT?"}
  oh -- yes --> fatal{"Battery temperature<br/>above FATAL_BAT_TEMP (62 °C)?"}
  fatal -- yes --> sd1["Shut down the robot"]
  fatal -- no --> crit{"Battery temperature<br/>above CRITICAL_BAT_TEMP (55 °C)?"}
  crit -- yes --> stop["Trigger the e-stop,<br/>AUX power off"]
  stop --> fan["Fan on"]
  crit -- no --> fan
  oh -- no --> dead
  fan --> dead{"Battery health<br/>DEAD?"}
  dead -- yes --> sd2["Shut down the robot"]
  dead -- no --> ov{"Battery health<br/>OVERVOLTAGE?"}
  ov -- yes --> stop2["Trigger the e-stop"]
  ov -- no --> fanctl(["Fan control"])
  stop2 --> fanctl
```

Every safety service call outside the fan control is wrapped in `ForceSuccess`, and the fan control is wrapped as one block. A call that fails (service missing, no answer within `ros_communication_timeout.response`, or `success: false`) is logged by its node and does not stop the other steps: when the e-stop cannot be triggered, the AUX power still goes off and the fan still goes on. It is tried again on the next tick that reaches it, except the startup fan, which runs only once. A service that is advertised but does not answer holds the steps after it for `ros_communication_timeout.response` (1 s) on each try, so with several such services the battery checks repeat only every few seconds. The tree therefore does not return FAILURE because of a failed call. Wrap the safety actions of a custom tree the same way, because a plain `Sequence` stops at the first child that fails.

The fan control that follows. The fan turns on once at startup. After that the temperature check runs only when `fan_turn_off_timeout` (`FAN_TURN_OFF_TIMEOUT`, 60 s) has passed since it last switched the fan, so the fan stays on or off for at least that long. A failed switch does not restart that time, so it is tried again on the next tick. The CPU temperature comes from `system_status`, the driver temperature is the hotter of the motor controllers.

```mermaid
flowchart TD
  start(["Fan control"]) --> first{"First tick?"}
  first -- yes --> on0["Fan on"]
  first -- no --> wait
  on0 --> wait{"FAN_TURN_OFF_TIMEOUT passed<br/>since the last fan switch?"}
  wait -- no --> idle["Leave the fan as it is"]
  wait -- yes --> hot{"CPU above CPU_FAN_ON_TEMP, or<br/>driver above DRIVER_FAN_ON_TEMP?"}
  hot -- yes --> on["Fan on"]
  hot -- no --> cool{"CPU at most CPU_FAN_OFF_TEMP, driver at most<br/>DRIVER_FAN_OFF_TEMP, battery not OVERHEAT?"}
  cool -- yes --> off["Fan off"]
  cool -- no --> idle
```

Default blackboard entries:

- `aux_state` [*bool*, default: **None**]: state of AUX Power.
- `bat_temp` [*double*, default: **None**]: moving average of the Battery temperature.
- `cpu_temp` [*double*, default: **None**]: moving average of the Built-in Computer's CPU temperature
- `driver_temp` [*double*, default: **None**]: moving average of driver temperature. Out of the two drivers, the one with the higher temperature is taken into account.
- `e_stop_state` [*bool*, default: **None**]: state of the E-stop.
- `fan_state` [*bool*, default: **None**]: state of the fan.

Default constant blackboard entries:

- `CPU_FAN_OFF_TEMP` [*double*, default: **60.0**]: refers to the `cpu.temp.fan_off` ROS parameter (70.0 in [`safety_manager.yaml`](./config/safety_manager.yaml)).
- `CPU_FAN_ON_TEMP` [*double*, default: **70.0**]: refers to the `cpu.temp.fan_on` ROS parameter (75.0 in [`safety_manager.yaml`](./config/safety_manager.yaml)).
- `CRITICAL_BAT_TEMP` [*float*, value: **55.0**]: Battery temperature in **[&deg;C]** above which an overheating battery triggers the e-stop and turns the AUX power off. Fixed in the node, not a ROS parameter.
- `DRIVER_FAN_OFF_TEMP` [*double*, default: **35.0**]: refers to the `driver.temp.fan_off` ROS parameter (45.0 in [`safety_manager.yaml`](./config/safety_manager.yaml)).
- `DRIVER_FAN_ON_TEMP` [*double*, default: **45.0**]: refers to the `driver.temp.fan_on` ROS parameter (50.0 in [`safety_manager.yaml`](./config/safety_manager.yaml)).
- `FAN_TURN_OFF_TIMEOUT` [*float*, default: **60.0**]: refers to the `fan_turn_off_timeout` ROS parameter.
- `FATAL_BAT_TEMP` [*float*, value: **62.0**]: Battery temperature in **[&deg;C]** above which an overheating battery shuts the robot down. Fixed in the node, not a ROS parameter.
- `POWER_SUPPLY_HEALTH_UNKNOWN` [*unsigned*, value: **0**]: power supply status constant obtained from the `sensor_msgs::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN`.
- `POWER_SUPPLY_HEALTH_GOOD` [*unsigned*, value: **1**]: power supply status constant obtained from the `sensor_msgs::BatteryState::POWER_SUPPLY_HEALTH_GOOD`.
- `POWER_SUPPLY_HEALTH_OVERHEAT` [*unsigned*, value: **2**]: power supply status constant obtained from the `sensor_msgs::BatteryState::POWER_SUPPLY_HEALTH_OVERHEAT`.
- `POWER_SUPPLY_HEALTH_DEAD` [*unsigned*, value: **3**]: power supply status constant obtained from the `sensor_msgs::BatteryState::POWER_SUPPLY_HEALTH_DEAD`.
- `POWER_SUPPLY_HEALTH_OVERVOLTAGE` [*unsigned*, value: **4**]: power supply status constant obtained from the `sensor_msgs::BatteryState::POWER_SUPPLY_HEALTH_OVERVOLTAGE`.
- `POWER_SUPPLY_HEALTH_UNSPEC_FAILURE` [*unsigned*, value: **5**]: power supply status constant obtained from the `sensor_msgs::BatteryState::POWER_SUPPLY_HEALTH_UNSPEC_FAILURE`.
- `POWER_SUPPLY_HEALTH_COLD` [*unsigned*, value: **6**]: power supply status constant obtained from the `sensor_msgs::BatteryState::POWER_SUPPLY_HEALTH_COLD`.
- `POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE` [*unsigned*, value: **7**]: power supply status constant obtained from the `sensor_msgs::BatteryState::POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE`.
- `POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE` [*unsigned*, value: **8**]: power supply status constant obtained from the `sensor_msgs::BatteryState::POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE`.

Expected blackboard entries:

- `signal_shutdown` [*pair(bool, string)*, default: **(false, '')**]: flag to shutdown robot with information to display while shutting down. Set by the `SignalShutdown` node; the node then runs the Shutdown tree.

### Shutdown

A tree responsible for the graceful shutdown of robot components, user computers, and the Built-in Computer. By default, it will proceed to shutdown all computers defined in a YAML file with a path defined by the `shutdown_hosts_path` ROS parameter.

```mermaid
flowchart TD
  req(["Shutdown requested: power button,<br/>signal_shutdown or the battery<br/>undervoltage protection"]) --> uvp{"Battery undervoltage<br/>protection latched?"}
  uvp -- yes --> part["UVP part, built into the node:<br/>user computers with a capped wait,<br/>then AUX power off"]
  part --> hosts
  uvp -- no --> hosts["Shut down the hosts from SHUTDOWN_HOSTS_FILE,<br/>each waited for up to its own timeout"]
  hosts -- "success or not" --> local["Power off the Built-in Computer<br/>(SHUTDOWN_LOCALHOST_COMMAND)"]
```

Only the last two steps are the default [`shutdown.xml`](./behavior_trees/shutdown.xml). The UVP part is described in [Battery Undervoltage Protection](#battery-undervoltage-protection-uvp).

Default constant blackboard entries:

- `SHUTDOWN_HOSTS_FILE` [*string*, default: **""**]: refers to `shutdown_hosts_path` ROS parameter.
- `SHUTDOWN_LOCALHOST_COMMAND` [*string*]: command that powers the Built-in Computer off through `org.freedesktop.login1`. Fixed in the node.

### Modifying Behavior Trees

Each behavior tree can be easily customized to enhance its functions and capabilities. To achieve this, we recommend using Groot2, a powerful tool for developing and modifying behavior trees. To install Groot2 and learn how to use it, please refer to the [official guidelines](https://www.behaviortree.dev/groot).

When creating a new BehaviorTree project, it is advised to use an existing project as a guideline and leverage it for reference. You can study the structure and implementation of the behavior trees in the existing project to inform your own development process. The project should consist of `Lights` behavior tree or both `Safety` and `Shutdown` behavior tree. Additionally, you have the option to incorporate some of the files used in the existing project into your own project. By utilizing these files, you can benefit from the work already done and save time and effort in developing certain aspects of the behavior trees.

> [!NOTE]
> It is essential to exercise caution when modifying the trees responsible for safety or shutdown and ensure that default behaviors are not removed.
>
> Remember to use the files from the existing project in a way that avoids conflicts, such as by saving them under new names to ensure they don't overwrite any existing files.

When modifying behavior trees, you have the flexibility to use standard BehaviorTree.CPP nodes or leverage nodes created specifically for Panther, as detailed in the [Nodes](#nodes) section. Additionally, if you have more specific requirements, you can even create your own custom Behavior Tree nodes. However, this will involve modifying the package and rebuilding the project accordingly.

To use your customized project, you can modify the `bt_project_path` ROS parameter, or set the `lights_bt_project_path` and `safety_bt_project_path` launch arguments of `manager.launch.yaml`.

### Real-time Visualization

Groot2 also provides a real-time visualization tool that allows you to see and debug actively running trees. To use this tool with trees launched with the `husarion_ugv_manager` package, you need to launch the driver with `use_groot:=true` (the publishers are off by default because they accept connections from any network interface) and specify the port associated with the tree you want to visualize. The ports for each tree are listed below:

- Lights tree: `10.15.20.2:5555`
- Safety tree: `10.15.20.2:6666`
- Shutdown tree: `10.15.20.2:7777`
- UVP shutdown sequence: `10.15.20.2:8888`

These are the defaults. The lights tree follows the lights manager's `bt_server_port`; the safety tree follows the safety manager's `bt_server_port`, with the shutdown tree 1111 and the UVP shutdown sequence 2222 above it.
