# husarion_ugv_lights

Package used to control the Husarion UGV robot's lights.

## How a frame reaches the LEDs

```mermaid
flowchart LR
  manager["lights_manager<br/>(behavior tree)"]
  user["Your software"]
  controller["lights_controller<br/>one animation per layer,<br/>layers blended into a frame"]
  driver["lights_driver<br/>checks frame age,<br/>applies brightness"]
  hw["hardware_controller"]
  leds[["Front and rear<br/>bumper LEDs (APA102)"]]
  sim[["Gazebo LED strips<br/>(simulation)"]]

  manager -- "lights/set_animation" --> controller
  user -- "lights/set_animation" --> controller
  controller -- "lights/channel_1_frame<br/>lights/channel_2_frame" --> driver
  controller -. "same topics, through<br/>the ROS-Gazebo bridge" .-> sim
  driver -- "hardware/led_control_enable<br/>(at startup)" --> hw
  driver -- "SPI" --> leds
```

An animation is requested by its ID with `lights/set_animation`, from the lights manager or from your own software. `lights_controller` takes the animation definitions from `{robot_model}_animations.yaml` and `user_led_animations_path`, keeps one animation per layer (priority) on each segment, blends the layers and publishes one image per LED channel, updated at `controller_frequency` (see `frame_keepalive_period` for when unchanged frames are sent). `lights_driver` asks the hardware controller once for control over the LEDs, drops frames older than `frame_timeout`, applies the global brightness and writes the frames to the strips over SPI, unless the output is switched off with `lights/enable`. In simulation `lights_driver` does not run and the Gazebo LED strips show the frames. The default animations are shown for [Panther](./ANIMATIONS_PANTHER.md) and [Lynx](./ANIMATIONS_LYNX.md). Layers, segments and animation types are described in [CONFIGURATION.md](./CONFIGURATION.md), the whole driver in [Architecture](../docs/ARCHITECTURE.md#power-safety-and-lights).

## Launch files

This package contains:

- `lights.launch.yaml`: Responsible for launching the nodes required to control the robot's lights.

### Launch arguments

- `lights_frame_keepalive_period` [*float*, default: **0.0**]: Passed to the `frame_keepalive_period` parameter of `LightsControllerNode`. It only skips the driver's SPI write of an unchanged frame; on a Lynx most of the lights CPU is the controller's 50 Hz tick, which it does not reduce. `bringup.launch.yaml` forwards it.

## Configuration Files

- [`{robot_model}_animations.yaml`](./config): Defines and describes the appearance and parameters of the animations for specific robot.
- [`{robot_model}_driver.yaml`](./config): Defines and describes specific hardware configuration for specific robot.
- [`lights_controller_parameters.yaml`](./src/lights_controller_parameters.yaml): Defines parameters for `lights_controller_node`.
- [`lights_driver_parameters.yaml`](./src/lights_driver_parameters.yaml): Defines parameters for `lights_driver_node`.

## ROS Nodes

### LightsControllerNode

This node is of type rclcpp_components is responsible for processing animations and publishing frames to `light_driver` node.

#### Publishers

- `lights/channel_1_frame` [*sensor_msgs/Image*, encoding: **RGBA8**, height: **1**, width: **num_led**]: An animation frame to be displayed on robot Front Bumper Lights.
- `lights/channel_2_frame` [*sensor_msgs/Image*, encoding: **RGBA8**, height: **1**, width: **num_led**]: An animation frame to be displayed on robot Rear Bumper Lights.

With `frame_keepalive_period` above 0 a frame is published when it changes and at least once per period. The topics are not latched, so a subscriber that joins late, such as `ros2 topic echo` or a simulation bridge, sees nothing until the next change or keep-alive. A frame the driver dropped, for example one that arrived after `frame_timeout`, is not repeated until the period expires, so the strip can stay one frame behind for up to that long. The period is capped at 5 s for that reason.

#### Service Servers

- `lights/set_animation` [*husarion_ugv_msgs/SetLEDAnimation*]: Allows setting animation on Bumper Lights based on animation ID.

#### Parameters

- `animations_config_path` [*string*, default: **$(find husarion_ugv_lights)/husarion_ugv_lights/config/{robot_model}_animations.yaml**]: Path to a YAML file with a description of led configuration. This file includes definition of robot panels, virtual segments and default animations.
- `controller_frequency` [*float*, default: **50.0**]: Frequency [Hz] at which the lights controller node will process animations.
- `frame_keepalive_period` [*float*, default: **0.0**]: Time [s] after which an unchanged frame is published again, between **0.0** and **5.0**. Above 0 frames are otherwise published only when they change. **0** publishes every frame. Set by the `lights_frame_keepalive_period` launch argument.
- `user_led_animations_path` [*string*, default: **None**]: Path to a YAML file with a description of the user defined animations.

### LightsDriverNode

This node is of type rclcpp_components is responsible for displaying frames on the robot's lights.

#### Publishers

- `diagnostics` [*diagnostic_msgs/DiagnosticArray*]: Lights diagnostic messages. The `Lights driver status` task shows the LED control state, the `lights/enable` output state and the brightness. It reports the frames dropped since its last report and the last reason; frames rejected while LED control is not granted yet are not counted. The task warns when more than 2 were dropped in one report, that is above 2 per second with the default `diagnostic_updater.period` of 1 s; single dropped frames no longer broadcast a WARN of their own.
- `lights/output_state` [*husarion_ugv_msgs/LEDOutputState*, latched]: State of the physical LED output: the `lights/enable` switch, whether LED control is granted and the global brightness. Published on every change.

#### Subscribers

- `lights/channel_1_frame` [*sensor_msgs/Image*, encoding: **RGBA8**, height: **1**, width: **num_led**]: Frame to be displayed on robot Front Bumper Lights.
- `lights/channel_2_frame` [*sensor_msgs/Image*, encoding: **RGBA8**, height: **1**, width: **num_led**]: Frame to be displayed on robot Rear Bumper Lights.

#### Service Servers

- `lights/enable` [*std_srvs/SetBool*]: Switches the physical LED output. While off, frames are still received and checked, nothing is written to the strips, and the strips are blanked once so they do not keep the last frame. Switching it on writes the latest frame again. The LED control grant also writes the latest frame after clearing the strips, so a frame that arrived before the grant is shown.
- `lights/set_brightness` [*husarion_ugv_msgs/SetLEDBrightness*]: Allows setting global LED brightness, value ranges from **0.0** to **1.0**. With LED control granted and the output on, the latest frame is written again with the new brightness. If that write fails, the call returns `success = false` with the reason in `message`; the brightness is still kept for the next frames.

#### Service Clients

- `hardware/led_control_enable` [*std_srvs/SetBool*]: Makes SBC controlling LEDs.

#### Parameters

- `frame_timeout` [*float*, default: **0.1**]: Time in **[s]** after which an incoming frame will be considered too old.
- `global_brightness` [*float*, default: **1.0**]: LED global brightness. The range between **[0.0, 1.0]**.
- `led_output_enabled` [*bool*, default: **true**]: Startup state of the physical LED output, see the `lights/enable` service.
- `led_control_retry_forever` [*bool*, default: **true**]: Keep asking for LED control at startup until the hardware grants it, so the lights survive a hardware interface that starts late. Not a launch argument; set it in `config/{robot_model}_driver.yaml`. With **false** the driver gives up after three attempts and the lights container exits, which stops the launch. It covers startup only: control lost later, for example when the hardware interface restarts, is not asked for again.
- `spi_speed_hz` [*int*, default: **0**]: SPI clock of both LED channels in **[Hz]**: **0** for the default of 800000, the clock the robots passed EMC testing with, or a value between **100000** and **20000000**. Another clock changes the emissions of the strip cables. Not a launch argument. Change it at runtime, from the next frame and until the driver restarts, with `ros2 param set /{namespace}/lights_driver spi_speed_hz 1000000`; an invalid value is refused and the old clock kept. For a permanent change set it in `config/{robot_model}_driver.yaml`; with an invalid value there the driver does not load and the strips stay dark.
- `channel_1_num_led` [*int*, default: **46**]: Number of LEDs in the first bumper.
- `channel_2_num_led` [*int*, default: **46**]: Number of LEDs in the second bumper.

The driver logs the requested SPI clock at start and on every change, with the clock the Raspberry Pi really runs: its divider only reaches some clocks, so it takes the next lower one. A frame is sent as one SPI message of transfers of at most 64 bytes, which keeps the Raspberry Pi off DMA and its busy-wait on CPU 0.
