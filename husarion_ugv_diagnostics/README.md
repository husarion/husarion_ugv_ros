# husarion_ugv_diagnostics

Package containing nodes monitoring and publishing the Built-in Computer status of Husarion UGV.

## Launch Files

- `system_monitor.launch.yaml`: Launch a node that analyzes the state of the most important components in the robot

## Configuration Files

- [`system_monitor_parameters.yaml`](./src/system_monitor_parameters.yaml): Defines parameters for `system_monitor_node`.
- [`cmd_vel_source_monitor_parameters.yaml`](./src/cmd_vel_source_monitor_parameters.yaml): Defines parameters for `cmd_vel_source_monitor`.
- [`system_monitor.yaml`](./config/system_monitor.yaml): Contains parameters for `system_monitor_node` and `cmd_vel_source_monitor`.

## ROS Nodes

### system_monitor_node

Publishes the built-in computer system status, monitoring parameters such as CPU usage, RAM usage, disk usage, and CPU temperature.

#### Publishes

- `diagnostics` [*diagnostic_msgs/DiagnosticArray*]: System monitor diagnostic messages.
- `system_status` [*husarion_ugv_msgs/SystemStatus*]: Built-in computer system status, includes the most important computation-related parameters.

#### Parameters

- `cpu_temp_file_path` [*string*, default: **/sys/class/thermal/thermal_zone0/temp**]: Path to the file the CPU temperature is read from.
- `cpu_usage_warn_threshold` [*float*, default: **95.0**]: Threshold for CPU usage warning in percentage.
- `cpu_temperature_warn_threshold` [*float*, default: **80.0**]: Threshold for CPU temperature warning in degrees Celsius.
- `ram_usage_warn_threshold` [*float*, default: **90.0**]: Threshold for memory usage warning in percentage.
- `disk_usage_warn_threshold` [*float*, default: **90.0**]: Threshold for disk usage warning in percentage.
- `publish_frequency` [*double*, default: **5.0**]: System status publishing frequency [Hz].

### cmd_vel_source_monitor

Runs in the `system_monitor_node` process. `twist_mux_controller` picks one input by priority, but two publishers on the same input are not muxed: their messages interleave. A gamepad held with the sticks centred sends zeros at the joystick rate, so a Cockpit drive on `manual/cmd_vel` stutters or stops with nothing reported. The monitor tells publishers apart by their publisher GID and names their nodes from the ROS graph (Cockpit shows up as the rosbridge node).

#### Subscribes

- `manual/cmd_vel`, `autonomous/cmd_vel`, `cmd_vel` (`topics`) [*geometry_msgs/TwistStamped*]: Velocity inputs of `twist_mux_controller`.

#### Publishes

- `diagnostics` [*diagnostic_msgs/DiagnosticArray*]: `cmd_vel sources`, WARN while one input has two or more publishers active within `window_s` and at least one of them sends motion, with one value per input listing its publishers (`zeros only` or `motion`). Several publishers that only send zeros are not reported.

#### Parameters

- `topics` [*string_array*, default: **[manual/cmd_vel, autonomous/cmd_vel, cmd_vel]**]: Velocity inputs to watch.
- `window_s` [*double*, default: **1.0**]: A publisher counts as active, and as moving, if it sent such a command within this time [s].
