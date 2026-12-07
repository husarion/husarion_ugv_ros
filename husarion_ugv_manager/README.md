# husarion_ugv_manager

A package containing nodes responsible for high-level control of Husarion UGV. For how these nodes fit into the whole driver, see [Architecture](../docs/ARCHITECTURE.md#power-safety-and-lights). The default behavior trees are drawn in [CONFIGURATION.md](./CONFIGURATION.md#trees).

## Launch Files

This package contains:

- `manager.launch.yaml`: Responsible for launching behavior trees responsible for safety and LED animations scheduling.

## Configuration Files

- [`lights.xml`](./behavior_trees/lights.xml): BehaviorTree for managing lights.
- [`LightsBT.btproj`](./behavior_trees/LightsBT.btproj): BehaviorTree project for managing Panther lights.
- [`SafetyBT.btproj`](./behavior_trees/SafetyBT.btproj): BehaviorTree project for managing Panther safety protocols.
- [`safety.xml`](./behavior_trees/safety.xml): BehaviorTree for monitoring and managing dangerous situations.
- [`shutdown.xml`](./behavior_trees/shutdown.xml): BehaviorTree for initiating shutdown procedures.
- [`lights_manager_parameters.yaml`](./src/lights_manager_parameters.yaml): Defines parameters for the `lights_manager` node.
- [`lights_manager.yaml`](./config/lights_manager.yaml): Contains parameters for the `lights_manager` node.
- [`safety_manager_parameters.yaml`](./src/safety_manager_parameters.yaml): Defines parameters for the `safety_manager` node.
- [`safety_manager.yaml`](./config/safety_manager.yaml): Contains parameters for the `safety_manager` node.
- [`shutdown_hosts.yaml`](./config/shutdown_hosts.yaml): List with all hosts to request shutdown.

## ROS Nodes

### lights_manager_node

Node responsible for managing Bumper Lights animation scheduling.

#### Subscribers

- `battery/battery_status` [*sensor_msgs/BatteryState*]: State of the internal Battery.
- `battery/protection` [*husarion_ugv_msgs/BatteryProtection*]: Battery undervoltage protection state. Only with `uvp_enable`.
- `hardware/e_stop` [*std_msgs/Bool*]: State of emergency stop.
- `twist_mux_controller/source` [*std_msgs/String]: Source of the command velocity.

#### Service Clients (for Default Trees)

- `lights/set_animation` [*husarion_ugv_msgs/SetLEDAnimation*]: Allows setting animation on Bumper Lights based on animation ID.

#### Parameters

- `battery.anim_period.critical` [*float*, default: **15.0**]: Time in **[s]** to wait before repeating animation, indicating a critical Battery state.
- `battery.anim_period.low` [*float*, default: **30.0**]: Time in **[s]** to wait before repeating the animation, indicating a low Battery state.
- `battery.charging_anim_step` [*float*, default: **0.1**]: This parameter defines the minimum change in battery percentage required to trigger an update in the battery charging animation.
- `battery.percent.threshold.critical` [*float*, default: **0.1**]: If the Battery percentage drops below this value, an animation indicating a critical Battery state will start being displayed. Used only while the battery undervoltage protection does not govern the lights (`uvp_enable` off, its reactions off or its data stale); otherwise CRITICAL_BATTERY follows the protection state alone. A custom lights tree that does not read `charge_asap` keeps this threshold.
- `battery.percent.threshold.low` [*float*, default: **0.3**]: If the Battery percentage drops below this value, the animation indicating a low Battery state will start being displayed.
- `battery.percent.window_len` [*int*, default: **6**]: Moving average window length used to smooth out Battery percentage readings.
- `bt_project_path` [*string*, default: **""**]: Path to a BehaviorTree project. The launch file sets it to [`LightsBT.btproj`](./behavior_trees/LightsBT.btproj) (`lights_bt_project_path` launch argument).
- `bt_server_port` [*int*, default: **5555**]: Port of the Groot2 publisher of the lights tree.
- `use_groot` [*bool*, default: **false**]: Start the Groot2 publisher of the behavior trees. Set it with the `use_groot` launch argument. Turn it off when nothing attaches Groot2.
- `plugin_libs` [*list*, default: **Empty list**]: List with names of plugins that are used in the BT project.
- `ros_communication_timeout.availability` [*float*, default: **1.0**]: Timeout **[s]** to wait for a service/action while initializing BT node.
- `ros_communication_timeout.response` [*float*, default: **1.0**]: Timeout **[s]** to receive a service/action response after call.
- `ros_communication_timeout.startup` [*float*, default: **10.0**]: Timeout **[s]** to wait once at startup for the services in `startup_services` before the tree is built. `0.0` skips the wait, for example when the node runs without the lights or the hardware driver.
- `ros_plugin_libs` [*list*, default: **Empty list**]: List with names of ROS plugins that are used in a BT project.
- `startup_services` [*list*, default: **[lights/set_animation]**]: Services to wait for once at startup. The default is the one the default tree calls. An empty list skips the wait. The node answers its parameter services while it waits.
- `timer_frequency` [*float*, default: **10.0**]: Frequency **[Hz]** at which lights tree will be ticked.
- `uvp_enable` [*bool*, default: **true**]: Shows the CRITICAL_BATTERY animation while the battery undervoltage protection asks to charge, whatever the charge percentage, and the UVP_DRIVE_WINDOW countdown during its drive window. Not a launch argument. See [Battery Undervoltage Protection](./CONFIGURATION.md#battery-undervoltage-protection-uvp).

### safety_manager_node

Node responsible for managing safety features, and software shutdown of components.

On soft shutdown the node also logs the reason with `syslog(3)` at `daemon.warning`, tagged with the program name (`safety_manager_node`). In a container this needs the host's `/dev/log` socket mounted, for example in the compose file:

```yaml
volumes:
  - /dev/log:/dev/log
```

Otherwise the line is dropped.

#### Subscribers

- `battery/battery_status` [*sensor_msgs/BatteryState*]: State of the internal Battery.
- `battery/protection` [*husarion_ugv_msgs/BatteryProtection*]: Battery undervoltage protection state. Only with `uvp_enable`.
- `hardware/e_stop` [*std_msgs/Bool*]: State of emergency stop.
- `hardware/io_state` [*husarion_ugv_msgs/IOState*]: State of IO pins.
- `hardware/robot_driver_state` [*husarion_ugv_msgs/RobotDriverState*]: State of motor controllers.
- `system_status` [*husarion_ugv_msgs/SystemStatus*]: Built-in computer system status, includes the most important computation-related parameters.

#### Service Clients (for Default Trees)

- `hardware/aux_power_enable` [*std_srvs/SetBool*]: Enables Aux Power output.
- `hardware/e_stop_trigger` [*std_srvs/Trigger*]: Triggers E-stop.
- `hardware/fan_enable` [*std_srvs/SetBool*]: Enables fan.

#### Publishers

- `diagnostics` [*diagnostic_msgs/DiagnosticArray*]: The "Battery protection reaction" task. Only with `uvp_enable`.

#### Service Clients (Battery Undervoltage Protection)

- `hardware/aux_power_enable` [*std_srvs/SetBool*]: Turns the AUX power off at the UVP trip with `uvp.aux_off_at_trip`, and in the UVP shutdown sequence. Only with `uvp_enable`.

#### Parameters

- `battery.temp.window_len` [*int*, default: **6**]: Moving average window length used to smooth out temperature readings of the Battery.
- `bt_project_path` [*string*, default: **""**]: Path to a BehaviorTree project. The launch file sets it to [`SafetyBT.btproj`](./behavior_trees/SafetyBT.btproj) (`safety_bt_project_path` launch argument).
- `bt_server_port` [*int*, default: **6666**]: Currently ignored: the safety, shutdown and UVP shutdown trees publish on the fixed ports 6666, 7777 and 8888, see [Real-time Visualization](./CONFIGURATION.md#real-time-visualization).
- `cpu.temp.fan_off` [*float*, default: **60.0**]: Temperature in **[&deg;C]** of the Built-in Computer's CPU, below which the fan is turned off.
- `cpu.temp.fan_on` [*float*, default: **70.0**]: Temperature in **[&deg;C]** of the Built-in Computer's CPU, above which the fan is turned on.
- `cpu.temp.window_len` [*int*, default: **6**]: Moving average window length used to smooth out temperature readings of the Built-in Computer's CPU.
- `driver.temp.fan_off` [*float*, default: **35.0**]: Temperature in **[&deg;C]** of any drivers below which the fan is turned off.
- `driver.temp.fan_on` [*float*, default: **45.0**]: Temperature in **[&deg;C]** of any drivers above which the fan is turned on.
- `driver.temp.window_len` [*int*, default: **6**]: Moving average window length used to smooth out the temperature readings of each driver.
- `fan_turn_off_timeout` [*float*, default: **60.0**]: Minimal time in **[s]**, after which the fan may be turned off.
- `use_groot` [*bool*, default: **false**]: Start the Groot2 publisher of the behavior trees. Set it with the `use_groot` launch argument. Turn it off when nothing attaches Groot2.
- `plugin_libs` [*list*, default: **Empty list**]: List with names of plugins that are used in the BT project.
- `ros_communication_timeout.availability` [*float*, default: **1.0**]: Timeout **[s]** to wait for a service/action while initializing BT node.
- `ros_communication_timeout.response` [*float*, default: **1.0**]: Timeout **[s]** to receive a service/action response after call.
- `ros_communication_timeout.startup` [*float*, default: **10.0**]: Timeout **[s]** to wait once at startup for the services in `startup_services` before the tree is built. `0.0` skips the wait, for example when the node runs without the lights or the hardware driver.
- `ros_plugin_libs` [*list*, default: **Empty list**]: List with names of ROS plugins that are used in a BT project.
- `shutdown_hosts_path` [*string*, default: **""**]: Path to a YAML file containing a list of hosts to request shutdown. To correctly format the YAML file, include a **hosts** field consisting of a list with the following fields:
  - `ip` [*string*, default: **None**]: IPv4 or IPv6 address or host name of a host to shutdown using HTTP request. A host with any other value is skipped and an error is logged.
  - `port` [*string*, default: **3003**]: HTTP communication port, a number in 1-65535. A host with any other value is skipped and an error is logged.
  - `secret` [*string*, default: **husarion**]: Secret to sign HTTP request with.
  - `timeout` [*string*, default: **5.0**]: Time in **[s]** to wait for the host to shutdown. The Built-in Computer will turn off after all computers are shutdown or reached timeout. Keep in mind that hardware will cut power off after a given time after pressing the power button. Refer to the hardware manual for more information.
- `startup_services` [*list*, default: **[hardware/e_stop_trigger]**]: Services to wait for once at startup, before the safety tree is built. The default is the one the default tree calls. An empty list skips the wait. The shutdown tree does not wait: a power button press during the wait shuts down at once.
- `timer_frequency` [*float*, default: **10.0**]: Frequency **[Hz]** at which safety tree will be ticked.
- `uvp_enable` [*bool*, default: **true**]: Acts on the battery undervoltage protection: AUX power off at the trip, the stop timeout and the UVP shutdown sequence. Adds the "Battery protection reaction" diagnostic task. Not a launch argument. See [Battery Undervoltage Protection](./CONFIGURATION.md#battery-undervoltage-protection-uvp).
