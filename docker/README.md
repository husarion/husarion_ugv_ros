# Docker

Docker images dedicated to Husarion Panther ROS system and simulation.

## Docker Images

Docker images are automatically deployed to Docker Hub. The image tag includes information about the ROS distribution, the version of the [husarion_ugv_ros](https://github.com/husarion/husarion_ugv_ros/tree/ros2) repository, and the date of release. Additionally, stable image versions are tagged with `stable` and recommended for production use.
Below, you can find a list of available Docker images. To access the latest tag, simply follow the provided links:

- [husarion/panther](https://hub.docker.com/r/husarion/panther) - ROS packages for Panther robot,
- [husarion/panther-gazebo](https://hub.docker.com/r/husarion/panther-gazebo) - Simulation for Panther robot in Gazebo-classic.

### Hardware image layout

The hardware image (`husarion/husarion-ugv`) holds the built install space in `/ros2_ws/install` and its runtime dependencies. It has no `/ros2_ws/src`, no `/ros2_ws/build`, no C toolchain and no build-only dependencies, and the install space is not symlinked into the sources.

To change a launch or config file of the driver without rebuilding, bind-mount it over its copy in `/ros2_ws/install/<package>/share/<package>/`. A mount over `/ros2_ws/src` has no effect.

To build your own packages against the driver, use the `builder` stage of [Dockerfile.hardware](./Dockerfile.hardware) (`docker build --target builder -f docker/Dockerfile.hardware .` from the repository root) or the simulation image. The `builder` stage is a build environment only: it lacks the entrypoint setup of the robot environment, so run the driver from the full image.

A local build keeps the dependency layer, including its `apt-get upgrade`, cached as long as the package manifests do not change. Pass a new `--build-arg APT_CACHE_BUST=<value>` (for example the date) to rebuild it with current packages.

The `Build Docker` workflow takes this layer from the last published image of the branch or of `ros2-devel` and renews it every week. Releases always install current packages. For any other build, select `fresh_packages`, also when the build stops with a request for a new `APT_CACHE_BUST`.

## Updating Panther Software

> [!Note]
> Latest Panther Docker images are compatible with Built-in Computer OS version 2.0.0 and newer. If your operating system is older, please ensure you update it before proceeding. **[COMING SOON]** Follow [operating system reinstallation](ros2-os-instalation-link) for more info.

Connect to Panther's Built-in Computer:

```bash
ssh husarion@10.15.20.2
```

## Quick Start

Depending on your needs, you can run Docker to quickly launch the physical robot or run a simulation. To do this, clone this repository to your robot or computer.

```bash
cd docker/demo
```

### 🤖 Robot

1. (Optional) Override configuration files.

   The driver reads its configuration from the image and uses a file from `/home/husarion/config` (mounted at `/config`) only where one exists: `/config/<package>/<path>` replaces the default `<path>` of that package, for example `/config/husarion_ugv_controller/config/WH01_controller.yaml`. Delete the file to go back to the default. Defaults that change in a newer image apply to every file you have not overridden.

   To start from a default, copy it out of the image and edit the copy:

   ```bash
   mkdir -p /home/husarion/config/husarion_ugv_controller/config
   docker run --rm husarion/husarion-ugv:jazzy-<newest_tag> cat /ros2_ws/install/husarion_ugv_controller/share/husarion_ugv_controller/config/WH01_controller.yaml > /home/husarion/config/husarion_ugv_controller/config/WH01_controller.yaml
   ```

   > [!NOTE]
   > `update_config_directory` copies every default into `/config`, which turns all of them into overrides: later image updates no longer change those files. A `/config` filled by an older image works the same way. Delete the copies you did not change to get the defaults back. `update_config_directory --missing-only` copies only the files missing from `/config` and never overwrites one.

2. Activate Panther

   ```bash
   docker compose -f compose.hardware.yaml up
   ```

   Extra bringup launch arguments can be passed in the `BRINGUP_EXTRA_ARGS` variable. They are appended to the default arguments, and the last value given for an argument wins, so they can also override a default such as `launch_gamepad:=false`:

   ```bash
   BRINGUP_EXTRA_ARGS="log_level:=WARN wheel_type:=WH05" docker compose -f compose.hardware.yaml up
   ```

   Compose reads the variable from the shell or from a `.env` file next to the compose file (a line `BRINGUP_EXTRA_ARGS=log_level:=WARN wheel_type:=WH05`), not from the service's `env_file`.

3. Launch Visualization on PC

   ```bash
   xhost local:root
   docker compose -f compose.rviz.yaml up
   ```

> [!NOTE]
> To use the latest version of the image, run the `docker compose pull` command and rerun above commands.

### 💻 Gazebo Simulation

To give Docker access to your screen run:

```bash
xhost local:docker
docker compose -f compose.simulation.yaml up
```

> [!NOTE]
>
> 1. You can change robot model and namespace by editing the launch command in `compose.simulation.yaml`.
> 2. If you have an NVIDIA GPU, it is worth changing the compose configuration from `cpu-config` to `gpu-config`. For this purpose, it is necessary to install [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html). With NVIDIA Container Toolkit installed, modify following Docker compose file by replacing `*cpu-config` with `*gpu-config`: [compose.simulation.yaml](./demo/compose.simulation.yaml).
