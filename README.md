# husarion_ugv_ros

ROS 2 packages for Husarion UGV (Unmanned Ground Vehicle). The repository is a collection of necessary packages enabling the launch of the Lynx and Panther robots.

[![pre-commit](https://img.shields.io/badge/pre--commit-enabled-brightgreen?logo=pre-commit)](https://github.com/pre-commit/pre-commit)

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="https://github-readme-figures.s3.eu-central-1.amazonaws.com/panther/panther_ros/day_with_lights.png">
  <img alt="Panther preview" src="https://github-readme-figures.s3.eu-central-1.amazonaws.com/panther/panther_ros/day_no_lights.png">
</picture>

## Quick start

### Create workspace

```bash
mkdir ~/husarion_ws
cd ~/husarion_ws
git clone -b ros2 https://github.com/husarion/husarion_ugv_ros.git src/husarion_ugv_ros
```

### Build

The repository holds the code for both the real robot and the simulation. Pick the target with the `.repos` file and the package passed to `--packages-up-to`.

Real robot:

```bash
vcs import src < src/husarion_ugv_ros/husarion_ugv/hardware_deps.repos

sudo rosdep init
rosdep update --rosdistro $ROS_DISTRO
rosdep install -y -i --from-paths $(colcon list --packages-up-to husarion_ugv --paths-only)

source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install --packages-up-to husarion_ugv --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

source install/setup.bash
```

Simulation:

```bash
vcs import src < src/husarion_ugv_ros/husarion_ugv/simulation_deps.repos

sudo rosdep init
rosdep update --rosdistro $ROS_DISTRO
rosdep install -y -i --from-paths $(colcon list --packages-up-to husarion_ugv_gazebo --paths-only)

source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install --packages-up-to husarion_ugv_gazebo --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

source install/setup.bash
```

> [!NOTE]
> To have both targets in one workspace, import both `.repos` files, run `rosdep install -y -i --from-paths src` and build with `--packages-up-to husarion_ugv husarion_ugv_gazebo`.

>[!NOTE]
> To build code on a real robot you need to run above commands on the robot Built-in Computer.

### Running

Real robot:

```bash
ros2 launch husarion_ugv_bringup bringup.launch.yaml
```

Simulation:

```bash
ros2 launch husarion_ugv_gazebo simulation.launch.yaml
```

> [!IMPORTANT]
> You can change spawning robot in simulation, by adding `robot_model:={robot_model}` argument.

#### Namespaces

`bringup.launch.yaml` and `spawn_robot.launch.yaml` push `namespace` for every node of the robot and remap `/tf` and `/tf_static` to the namespaced `tf` and `tf_static`. Frame names are never prefixed in the robot's own topics (`base_link`, `odom`, `imu_link`, sensor frames), so configuration files are the same for every robot. `tf_mode` selects what is visible outside the namespace:

- `namespaced` (default): only `/<namespace>/tf` and `/<namespace>/tf_static`. This is the layout Nav2 expects for several robots.
- `prefixed`: in addition, [tf_namespace_bridge](https://github.com/husarion/tf_namespace_bridge) republishes them on the global `/tf` and `/tf_static` with `<namespace>/` prefixed frames, e.g. for one RViz over several robots. Only TF is prefixed: `frame_id` in sensor and odometry messages stays unprefixed. In simulation, `add_world_transform:=True` then connects the robots' trees in `world`. The bridge must not run under a `/tf:=tf` remap, so do not include `bringup.launch.yaml` or `spawn_robot.launch.yaml` from a group that remaps `/tf`: the bridge detects the loop and exits, and the global `/tf` stays empty.

Without a namespace both modes are the same. The launch files of single packages (battery, lights, manager, localization, system monitor, teleop) no longer take `namespace` and run in the namespace pushed by their caller, so started on their own they run without one; a `namespace:=` passed to them is ignored. `controller.launch.yaml` and `load_urdf.launch.yaml` still take `namespace`, but only to render names in the URDF and configs, not to push it. `rviz.launch.yaml`, `nmea_navsat.launch.yaml` and `visualize_fake_robot.launch.yaml` take and push it, so they can run on their own; included from a launch file that already pushes the namespace they get `namespace:=''`. On Panther and Lynx the driver runs without a namespace behind [ros2_airlock](https://github.com/husarion/ros2-airlock-release), which adds the robot namespace at its boundary: `tf.namespaced` gives `/<namespace>/tf` with these frames, `tf.merged` gives the global `/tf` with `<namespace>/` prefixed frames and also rewrites sensor headers, for one RViz over a fleet.

### Launch Arguments

Launch arguments are largely common to both simulation and physical robot. However, there is a group of arguments that apply only to hardware or only to the simulator. Below is a legend to the tables with all launch arguments.

| Symbol | Meaning                      |
| ------ | ---------------------------- |
| 🤖      | Available for physical robot |
| 🖥️      | Available in simulation      |

| 🤖   | 🖥️   | Argument                     | Description <br/> ***Type:*** `Default`                                                                                                                                                                                                                                                                            |
| --- | --- | ---------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| ❌   | ✅   | `add_world_transform`        | Add a static `world` -> `odom` at the spawn pose, on `/<namespace>/tf_static`. With `tf_mode:=prefixed` it is `world` -> `<namespace>/odom` on the global `/tf_static` and connects the prefixed TF trees of several robots. <br/> ***bool:*** `False` |
| ✅   | ✅   | `animations_config_path`     | Path to a YAML file with a description of led configuration. This file includes definition of robot panels, virtual segments and default animations. <br/> ***string:*** [`{robot_model}_animations.yaml`](./husarion_ugv_lights/config)                                                                           |
| ✅   | ❌   | `asset_server` | Start `husarion_asset_server`, which serves the robot's `package://` meshes and URDF resources on the `husarion_asset_server/get_asset` service. Off by default because the Husarion UGV OS runs its own asset server container. <br/> ***bool:*** `False` |
| ✅   | ❌   | `battery_config_path`        | Path to the battery driver configuration file. <br/> ***string:*** [`battery.yaml`](./husarion_ugv_battery/config/battery.yaml) |
| ✅   | ❌   | `common_dir_path`            | Directory with configuration overrides. A file at `<common_dir_path>/<package>/<path>` replaces the package's default `<path>` as a whole; a file that is not there uses the default. Applies to the defaults of `animations_config_path`, `components_config_path`, `controller_config_path`, `lights_bt_project_path` (only with `lights.xml` next to it), `localization_config_path`, `global_localization_config_path`, `shutdown_hosts_config_path`, `user_led_animations_path` and the joy2twist parameters. <br/> ***string:*** `""` (defaults only) |
| ✅   | ✅   | `components_config_path`     | Additional components configuration file. Components described in this file are dynamically included in robot's URDF. Available options are described in [the manual](https://husarion.com/manuals/panther/panther-options). <br/> ***string:*** [`components.yaml`](./husarion_ugv_description/config/components.yaml) |
| ✅   | ✅   | `controller_config_path`     | Path to controller configuration file. A path to custom configuration can be specified here. <br/> ***string:*** [`{wheel_type}_controller.yaml`](./husarion_ugv_controller/config/)                                                                                                                               |
| ✅   | ❌   | `controller_overlay_config_path` | Parameter file that `ros2_control_node` loads after `controller_config_path`, so its values override the ones there, e.g. `controller_manager` thread settings or a broadcaster `update_rate`. Entries are matched by node name like in the controller configuration file. A path that does not exist stops the launch. <br/> ***string:*** [`controller_overlay.yaml`](./husarion_ugv_controller/config/controller_overlay.yaml) (empty) |
| ✅   | ✅   | `disable_manager`            | Enable or disable manager_bt_node. <br/> ***bool:*** `False`                                                                                                                                                                                                                                                       |
| ✅   | ❌   | `allow_driving_on_wired_charger` | Allow the robot to drive while a wired charger is connected. With `False` the driver latches the e-stop when the charger is plugged in and refuses the reset as long as it is connected. `True` turns off both. Replaces `e_stop_reset_while_charging`. <br/> ***bool:*** `False` |
| ✅   | ❌   | `e_stop_reset_flags_dir`     | Directory of files, written by the host, that can refuse or permit the e-stop reset, for integrators of the robot's operating system, see [E-stop reset flags](./husarion_ugv_hardware_interfaces/README.md#e-stop-reset-flags). Empty turns the check off. <br/> ***string:*** `""` |
| ✅   | ❌   | `e_stop_reset_require_allow_file` | Refuse the e-stop reset unless `estop-reset-allowed` exists in `e_stop_reset_flags_dir`. The driver does not start with `True` and no directory, and nothing can reset the e-stop until the file exists. <br/> ***bool:*** `False` |
| ✅   | ❌   | `exit_on_wrong_hw` | Exit the launch when the hardware configuration is incorrect. With `False` it stays running but starts no nodes. <br/> ***bool:*** `False` |
| ✅   | ✅   | `gps`                        | GNSS source of the global filter (`odometry/global`): `auto` listens for NMEA from the robot's router (not in simulation) and uses `gps/fix` once it arrives, `external` uses `gps/fix` from another driver, `none` runs the local filter only. <br/> ***string:*** `auto` (choices: `auto`, `external`, `none`) |
| ✅   | ✅   | `global_localization_config_path` | Path to the global filter and `gps_localization` configuration file. <br/> ***string:*** [`global_localization.yaml`](./husarion_ugv_localization/config/global_localization.yaml) |
| ❌   | ✅   | `gz_battery_config_path`     | Path to the Gazebo `LinearBatteryPlugin` configuration file. <br/> ***string:*** [`battery_plugin.yaml`](./husarion_ugv_gazebo/config/battery_plugin.yaml) |
| ❌   | ✅   | `gz_bridge_config_path`      | Path to the parameter_bridge configuration file of the robot. <br/> ***string:*** [`robot_bridge.yaml`](./husarion_ugv_gazebo/config/robot_bridge.yaml) |
| ❌   | ✅   | `gz_sim_bridge_config_path`  | Path to the parameter_bridge configuration file of the world (clock). <br/> ***string:*** [`gz_bridge.yaml`](./husarion_ugv_gazebo/config/gz_bridge.yaml) |
| ❌   | ✅   | `gz_gui`                     | Run simulation with specific GUI layout. <br/> ***string:*** [`teleop.config`](https://github.com/husarion/husarion_gz_worlds/blob/main/config/teleop.config)                                                                                                                                                      |
| ❌   | ✅   | `gz_headless_mode`           | Run the simulation in headless mode. Useful when a GUI is not needed or to reduce the number of calculations. <br/> ***bool:*** `False`                                                                                                                                                                            |
| ❌   | ✅   | `gz_log_level`               | Adjust the level of console output. <br/> ***int:*** `1` (choices: `0`, `1`, `2`, `3`, `4`)                                                                                                                                                                                                                        |
| ❌   | ✅   | `gz_world`                   | Absolute path to SDF world file. <br/> ***string:*** [`husarion_world.sdf`](https://github.com/husarion/husarion_gz_worlds/blob/main/worlds/husarion_world.sdf)                                                                                                                                                    |
| ✅   | ✅   | `joy_dev` | Path to the joystick device of the gamepad. <br/> ***string:*** `/dev/input/js0` |
| ✅   | ✅   | `launch_gamepad`            | Enable robot control via gamepad. <br/> ***bool:*** `True` for physical robot; <br/> ***bool:*** `False` for simulation                                                                                                     |
| ✅   | ✅   | `lights_bt_project_path`     | Path to BehaviorTree project file, responsible for lights management. <br/> ***string:*** [`LightsBT.btproj`](./husarion_ugv_manager/behavior_trees/LightsBT.btproj)                                                                                                                                 |
| ✅   | ✅   | `lights_frame_keepalive_period` | Time in seconds after which the lights controller publishes an unchanged frame again, at most 5. **0** publishes every frame. <br/> ***float:*** `0.0` |
| ✅   | ✅   | `localization_config_path`   | Path to the local filter (`odom` -> `base_link`) configuration file. <br/> ***string:*** [`local_localization.yaml`](./husarion_ugv_localization/config/local_localization.yaml) |
| ✅   | ✅   | `log_level`                  | Sets verbosity of launched nodes. <br/> ***string:*** `INFO` (choices: `DEBUG`, `INFO`, `WARN`, `ERROR`, `FATAL`)                                                                                                                                                            |
| ✅   | ✅   | `namespace`                  | Namespace pushed for every node of the robot, together with its `tf` and `tf_static` topics. <br/> ***string:*** `env(ROBOT_NAMESPACE)`                                                                                                                                                                                                                                    |
| ✅   | ❌   | `nmea_params_path` | Path to the parameter file of the NMEA driver, used with `gps:=auto`. <br/> ***string:*** [`nmea_navsat.yaml`](./husarion_ugv_localization/config/nmea_navsat.yaml) |
| ✅   | ✅   | `publish_map_tf`             | Publish `map` -> `odom` from the global filter. Leave `False` when AMCL or SLAM owns that transform. <br/> ***bool:*** `False` |
| ❌   | ✅   | `robot_model`                | Specify robot model type. <br/> ***string:*** `env(ROBOT_MODEL_NAME)` (choices: `lynx`, `panther`)                                                                                                                                                                                                                      |
| ❌   | ✅   | `rviz_config` | Path to the RViz configuration file, used with `use_rviz:=True`. <br/> ***string:*** [`husarion_ugv.rviz`](./husarion_ugv_description/rviz/husarion_ugv.rviz) |
| ✅   | ✅   | `safety_bt_project_path`     | Path to BehaviorTree project file, responsible for safety and shutdown management. <br/> ***string:*** [`SafetyBT.btproj`](./husarion_ugv_manager/behavior_trees/SafetyBT.btproj)                                                                                                                    |
| ✅   | ✅   | `shutdown_hosts_config_path` | Path to file with list of hosts to request shutdown. <br/> ***string:*** [`shutdown_hosts.yaml`](./husarion_ugv_manager/config/shutdown_hosts.yaml)                                                                                                                                                                |
| ✅   | ❌   | `system_monitor_config_path` | Path to the system monitor configuration file. <br/> ***string:*** [`system_monitor.yaml`](./husarion_ugv_diagnostics/config/system_monitor.yaml) |
| ✅   | ✅   | `tf_mode`                    | `namespaced`: TF only in the robot namespace, frames without a prefix. `prefixed`: also a copy on the global `/tf` with `<namespace>/` prefixed frames ([tf_namespace_bridge](https://github.com/husarion/tf_namespace_bridge)). No effect without a namespace. <br/> ***string:*** `namespaced` (choices: `namespaced`, `prefixed`) |
| ✅   | ✅   | `use_ekf`                    | Enable or disable EKF. <br/> ***bool:*** `True`                                                                                                                                                                                                                                                                    |
| ✅   | ✅   | `use_groot`                  | Start the Groot2 publishers of the lights, safety and shutdown behavior trees. Each one keeps a ZMQ server and a heartbeat thread running, and accepts unauthenticated connections on every network interface, so it is off unless you attach Groot2. <br/> ***bool:*** `False` |
| ❌   | ✅   | `use_joint_state_publisher`           | Flag enabling joint_state_publisher to publish information about the wheel position. Should be false when there is a controller that sends this information. <br/> ***bool:*** `False`                                                                                                                             |
| ❌   | ✅   | `use_joint_state_publisher_gui`           | Flag enabling joint_state_publisher_gui to publish information about the wheel position. Should be false when there is a controller that sends this information. <br/> ***bool:*** `False`                                                                                                                             |
| ✅   | ❌   | `use_madgwick_filter`        | Determine the IMU orientation with the Madgwick filter. <br/> ***bool:*** `False` |
| ✅   | ❌   | `use_mag`                    | Use the IMU magnetometer in the Madgwick filter. Has an effect only with `use_madgwick_filter:=True` (off by default). The stock IMU sits inside the chassis next to the motors, where the magnetometer reading is disturbed. <br/> ***bool:*** `True` |
| ❌   | ✅   | `use_rviz`                   | Run RViz simultaneously. <br/> ***bool:*** `True`                                                                                                                                                                                                                                                                                   |
| ✅   | ✅   | `use_sim`                    | Whether simulation is used. <br/> ***bool:*** `False`                                                                                                                                                                                                                                                              |
| ✅   | ✅   | `user_led_animations_path`   | Path to a YAML file with a description of the user-defined animations. <br/> ***string:*** `''`                                                                                                                                                                                                                    |
| ✅   | ✅   | `wheel_config_path`          | Path to wheel configuration file. <br/> ***string:*** [`{wheel_type}.yaml`](./husarion_ugv_description/config)                                                                                                                                                                                                          |
| ✅   | ✅   | `wheel_type`                 | Specify the wheel type. If the selected wheel type is not 'custom', the wheel_config_path and controller_config_path arguments will be automatically adjusted and can be omitted. <br/> ***string:*** `WH01` (for Panther), `WH05` (for Lynx) (choices: `WH01`, `WH02`, `WH04`, `WH05`, `custom`)                  |
| ❌   | ✅   | `x`                          | Initial robot position in the global 'x' axis. <br/> ***float:*** `0.0`                                                                                                                                                                                                                                            |
| ❌   | ✅   | `y`                          | Initial robot position in the global 'y' axis. <br/> ***float:*** `-2.0`                                                                                                                                                                                                                                           |
| ❌   | ✅   | `z`                          | Initial robot position in the global 'z' axis. <br/> ***float:*** `0.2`                                                                                                                                                                                                                                            |
| ❌   | ✅   | `roll`                       | Initial robot 'roll' orientation. <br/> ***float:*** `0.0`                                                                                                                                                                                                                                                         |
| ❌   | ✅   | `pitch`                      | Initial robot 'pitch' orientation. <br/> ***float:*** `0.0`                                                                                                                                                                                                                                                        |
| ❌   | ✅   | `yaw`                        | Initial robot 'yaw' orientation. <br/> ***float:*** `0.0`                                                                                                                                                                                                                                                          |

> [!TIP]
>
> To read the arguments for individual packages, add the `-s` flag to the `ros2 launch` command (e.g. `ros2 launch husarion_ugv_bringup bringup.launch.yaml ​​-s`)

## Developer Info

### Setup pre-commit

This project uses pre-commit to maintain high quality of the source code. Install precommit after downloading the repository to apply the changes.

```bash
pre-commit install
```

### Unit testing

#### Running on laptop

The commands below test both targets, so import both `.repos` files and install the dependencies of the whole workspace first.

```bash
colcon build --symlink-install --packages-up-to husarion_ugv husarion_ugv_gazebo --cmake-args -DCMAKE_BUILD_TYPE=Release -DTEST_INTEGRATION=OFF
colcon test --packages-up-to husarion_ugv husarion_ugv_gazebo --packages-select-regex "husarion_ugv*"
```

#### Running on the Built-In Computer

```bash
colcon build --symlink-install --packages-up-to husarion_ugv --cmake-args -DCMAKE_BUILD_TYPE=Release -DTEST_INTEGRATION=ON
colcon test --packages-up-to husarion_ugv
```
