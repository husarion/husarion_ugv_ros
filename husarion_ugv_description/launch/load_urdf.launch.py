#!/usr/bin/env python3

# Copyright 2020 ros2_control Development Team
# Copyright 2024 Husarion sp. z o.o.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import ReplaceString


def generate_launch_description():
    common_dir_path = LaunchConfiguration("common_dir_path")
    declare_common_dir_path_arg = DeclareLaunchArgument(
        "common_dir_path",
        default_value="",
        description="Path to the common configuration directory.",
    )

    description_pkg = FindPackageShare("husarion_ugv_description")
    description_common_dir = PythonExpression(
        [
            "'",
            common_dir_path,
            "/husarion_ugv_description",
            "' if '",
            common_dir_path,
            "' else '",
            description_pkg,
            "'",
        ]
    )

    battery_config_path = LaunchConfiguration("battery_config_path")
    declare_battery_config_path_arg = DeclareLaunchArgument(
        "battery_config_path",
        description=(
            "Path to the Ignition LinearBatteryPlugin configuration file. "
            "This configuration is intended for use in simulations only."
        ),
        default_value="",
    )

    components_config_path = LaunchConfiguration("components_config_path")
    declare_components_config_path_arg = DeclareLaunchArgument(
        "components_config_path",
        default_value=PathJoinSubstitution([description_common_dir, "config", "components.yaml"]),
        description=(
            "Specify file which contains components. These components will be included in URDF."
            "Available options can be found in manuals: https://husarion.com/manuals"
        ),
    )

    use_madgwick_filter = LaunchConfiguration("use_madgwick_filter")
    declare_use_madgwick_filter_arg = DeclareLaunchArgument(
        "use_madgwick_filter",
        default_value="False",
        description="Determine orientation from IMU",
        choices=["True", "true", "False", "false"],
    )

    use_mag = LaunchConfiguration("use_mag")
    declare_use_mag_arg = DeclareLaunchArgument(
        "use_mag",
        default_value="True",
        description="Use the IMU magnetometer in the Madgwick filter.",
        choices=["True", "true", "False", "false"],
    )

    configure_thread_priority = LaunchConfiguration("configure_thread_priority")
    declare_configure_thread_priority_arg = DeclareLaunchArgument(
        "configure_thread_priority",
        default_value="0",
        description=(
            "SCHED_FIFO priority of the thread that configures the hardware. Threads it creates"
            " afterwards inherit it. 0 leaves it unchanged, so only the four RT threads run RT"
        ),
    )

    canopen_thread_priority = LaunchConfiguration("canopen_thread_priority")
    declare_canopen_thread_priority_arg = DeclareLaunchArgument(
        "canopen_thread_priority",
        default_value="70",
        description=(
            "SCHED_FIFO priority of the CANopen communication thread, 1-98. Keep it above the"
            " control loop"
        ),
    )

    rpdo_dispatch_priority = LaunchConfiguration("rpdo_dispatch_priority")
    declare_rpdo_dispatch_priority_arg = DeclareLaunchArgument(
        "rpdo_dispatch_priority",
        default_value="65",
        description=(
            "SCHED_FIFO priority of the RPDO dispatch threads. 0 sets none, so they keep the"
            " priority they inherit"
        ),
    )

    gpio_watchdog_priority = LaunchConfiguration("gpio_watchdog_priority")
    declare_gpio_watchdog_priority_arg = DeclareLaunchArgument(
        "gpio_watchdog_priority",
        default_value="60",
        description=(
            "SCHED_FIFO priority of the safety watchdog thread, 1-98. Keep it above the control loop"
        ),
    )

    gpio_monitor_priority = LaunchConfiguration("gpio_monitor_priority")
    declare_gpio_monitor_priority_arg = DeclareLaunchArgument(
        "gpio_monitor_priority",
        default_value="60",
        description=(
            "SCHED_FIFO priority of the GPIO monitor thread. 0 sets none, so it keeps the priority"
            " it inherits"
        ),
    )

    canopen_thread_cpu = LaunchConfiguration("canopen_thread_cpu")
    declare_canopen_thread_cpu_arg = DeclareLaunchArgument(
        "canopen_thread_cpu",
        default_value="-1",
        description="CPU the CANopen communication thread pins itself to. -1 leaves it unpinned",
    )

    rpdo_dispatch_cpu = LaunchConfiguration("rpdo_dispatch_cpu")
    declare_rpdo_dispatch_cpu_arg = DeclareLaunchArgument(
        "rpdo_dispatch_cpu",
        default_value="-1",
        description="CPU the RPDO dispatch threads pin themselves to. -1 leaves them unpinned",
    )

    gpio_watchdog_cpu = LaunchConfiguration("gpio_watchdog_cpu")
    declare_gpio_watchdog_cpu_arg = DeclareLaunchArgument(
        "gpio_watchdog_cpu",
        default_value="-1",
        description="CPU the safety watchdog thread pins itself to. -1 leaves it unpinned",
    )

    gpio_monitor_cpu = LaunchConfiguration("gpio_monitor_cpu")
    declare_gpio_monitor_cpu_arg = DeclareLaunchArgument(
        "gpio_monitor_cpu",
        default_value="-1",
        description="CPU the GPIO monitor thread pins itself to. -1 leaves it unpinned",
    )

    pdo_motor_states_timeout_ms = LaunchConfiguration("pdo_motor_states_timeout_ms")
    declare_pdo_motor_states_timeout_ms_arg = DeclareLaunchArgument(
        "pdo_motor_states_timeout_ms",
        default_value="15",
        description="Allowed age of the motor state PDOs in ms",
    )

    pdo_driver_state_timeout_ms = LaunchConfiguration("pdo_driver_state_timeout_ms")
    declare_pdo_driver_state_timeout_ms_arg = DeclareLaunchArgument(
        "pdo_driver_state_timeout_ms",
        default_value="75",
        description="Allowed age of the driver state PDOs in ms",
    )

    limit_tpdo_rates = LaunchConfiguration("limit_tpdo_rates")
    declare_limit_tpdo_rates_arg = DeclareLaunchArgument(
        "limit_tpdo_rates",
        default_value="False",
        description=(
            "Write TPDO inhibit and event timers into the motor controllers at boot. It caps the"
            " battery and temperature TPDO at about 25 Hz and gives the motor state TPDOs a 5 ms"
            " timer"
        ),
        choices=["True", "true", "False", "false"],
    )

    canopen_resync_watchdog = LaunchConfiguration("canopen_resync_watchdog")
    declare_canopen_resync_watchdog_arg = DeclareLaunchArgument(
        "canopen_resync_watchdog",
        default_value="False",
        description=(
            "Exit the driver with code 74 after canopen_resync_watchdog_timeout_s of continuous"
            " PDO timeout or 3 lost SDO confirmations within a minute, so that a restart policy"
            " initializes the CANopen master again"
        ),
        choices=["True", "true", "False", "false"],
    )

    canopen_resync_watchdog_timeout_s = LaunchConfiguration("canopen_resync_watchdog_timeout_s")
    declare_canopen_resync_watchdog_timeout_s_arg = DeclareLaunchArgument(
        "canopen_resync_watchdog_timeout_s",
        default_value="30",
        description="Seconds of continuous PDO timeout after which canopen_resync_watchdog exits",
    )

    uvp_enable = LaunchConfiguration("uvp_enable")
    declare_uvp_enable_arg = DeclareLaunchArgument(
        "uvp_enable",
        default_value="False",
        description=(
            "Enable the battery undervoltage protection. The hardware system then latches the"
            " e-stop when the battery driver reports a UVP trip."
        ),
        choices=["True", "true", "False", "false"],
    )

    e_stop_reset_flags_dir = LaunchConfiguration("e_stop_reset_flags_dir")
    declare_e_stop_reset_flags_dir_arg = DeclareLaunchArgument(
        "e_stop_reset_flags_dir",
        default_value="",
        description=(
            "Directory of files, written by the host, that can inhibit or permit the software"
            " e-stop reset: estop-reset-inhibit refuses it with its first line as the reason,"
            " estop-reset-allowed permits it when e_stop_reset_require_allow_file is set. Empty"
            " turns the check off"
        ),
    )

    e_stop_reset_require_allow_file = LaunchConfiguration("e_stop_reset_require_allow_file")
    declare_e_stop_reset_require_allow_file_arg = DeclareLaunchArgument(
        "e_stop_reset_require_allow_file",
        default_value="False",
        description=(
            "Refuse the software e-stop reset unless estop-reset-allowed exists in"
            " e_stop_reset_flags_dir, so a host that never wrote the directory keeps the e-stop"
            " latched"
        ),
        choices=["True", "true", "False", "false"],
    )

    wheel_type = LaunchConfiguration("wheel_type")
    controller_config_path = LaunchConfiguration("controller_config_path")
    declare_controller_config_path_arg = DeclareLaunchArgument(
        "controller_config_path",
        default_value=PathJoinSubstitution(
            [
                FindPackageShare("husarion_ugv_controller"),
                "config",
                PythonExpression(["'", wheel_type, "_controller.yaml'"]),
            ]
        ),
        description=(
            "Path to controller configuration file. By default, it is located in"
            " 'husarion_ugv_controller/config/{wheel_type}_controller.yaml'. You can also specify"
            " the path to your custom controller configuration file here. "
        ),
    )

    namespace = LaunchConfiguration("namespace")
    declare_namespace_arg = DeclareLaunchArgument(
        "namespace",
        default_value=EnvironmentVariable("ROBOT_NAMESPACE", default_value=""),
        description="Add namespace to all launched nodes.",
    )

    robot_model = LaunchConfiguration("robot_model")
    declare_robot_model_arg = DeclareLaunchArgument(
        "robot_model",
        default_value=EnvironmentVariable(name="ROBOT_MODEL_NAME", default_value="panther"),
        description="Specify robot model",
        choices=["lynx", "panther"],
    )

    use_sim = LaunchConfiguration("use_sim")
    declare_use_sim_arg = DeclareLaunchArgument(
        "use_sim",
        default_value="False",
        description="Whether simulation is used.",
        choices=["True", "true", "False", "false"],
    )

    wheel_config_path = LaunchConfiguration("wheel_config_path")
    declare_wheel_config_path_arg = DeclareLaunchArgument(
        "wheel_config_path",
        default_value=PathJoinSubstitution(
            [
                FindPackageShare("husarion_ugv_description"),
                "config",
                PythonExpression(["'", wheel_type, ".yaml'"]),
            ]
        ),
        description=(
            "Path to wheel configuration file. By default, it is located in "
            "'husarion_ugv_description/config/{wheel_type}.yaml'. You can also specify the path "
            "to your custom wheel configuration file here. "
        ),
    )

    default_wheel_type = {"lynx": "WH05", "panther": "WH01"}
    declare_wheel_type_arg = DeclareLaunchArgument(
        "wheel_type",
        default_value=PythonExpression([f"{default_wheel_type}['", robot_model, "']"]),
        description=(
            "Specify the wheel type. If the selected wheel type is not 'custom', "
            "the 'wheel_config_path' and 'controller_config_path' arguments will be "
            "automatically adjusted and can be omitted."
        ),
        choices=["WH01", "WH02", "WH04", "WH05", "custom"],
    )

    ns = PythonExpression(["'", namespace, "' + '/' if '", namespace, "' else ''"])

    orientation_covariance = PythonExpression(
        [
            "[1.8e-3, 0.0, 0.0, 0.0, 1.8e-3, 0.0, 0.0, 0.0, 1.8e-3] if '",
            use_madgwick_filter,
            "' in ['True', 'true'] else ",
            "[-1.0, 0.0, 0.0, 0.0, 1.8e-3, 0.0, 0.0, 0.0, 1.8e-3]",  # the first element of the orientation covariance is set to -1 according to the documentation: https://docs.ros.org/en/jazzy/p/sensor_msgs/msg/Imu.html
        ]
    )

    ns_controller_config_path = ReplaceString(
        controller_config_path,
        {
            "<namespace>/": ns,
            "<static_covariance_orientation>": orientation_covariance,
        },
    )

    # Get URDF via xacro
    imu_pos_x = os.environ.get("ROBOT_IMU_LOCALIZATION_X", "0.168")
    imu_pos_y = os.environ.get("ROBOT_IMU_LOCALIZATION_Y", "0.028")
    imu_pos_z = os.environ.get("ROBOT_IMU_LOCALIZATION_Z", "0.083")
    imu_rot_r = os.environ.get("ROBOT_IMU_ORIENTATION_R", "3.14")
    imu_rot_p = os.environ.get("ROBOT_IMU_ORIENTATION_P", "-1.57")
    imu_rot_y = os.environ.get("ROBOT_IMU_ORIENTATION_Y", "0.0")
    urdf_file = PythonExpression(["'", robot_model, ".urdf.xacro'"])
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("husarion_ugv_description"), "urdf", urdf_file]
            ),
            " use_sim:=",
            use_sim,
            " wheel_config_file:=",
            wheel_config_path,
            " controller_config_file:=",
            ns_controller_config_path,
            " battery_config_file:=",
            battery_config_path,
            " imu_xyz:=",
            f"'{imu_pos_x} {imu_pos_y} {imu_pos_z}'",
            " imu_rpy:=",
            f"'{imu_rot_r} {imu_rot_p} {imu_rot_y}'",
            " namespace:=",
            namespace,
            " components_config_path:=",
            components_config_path,
            " use_madgwick_filter:=",
            use_madgwick_filter,
            " use_mag:=",
            use_mag,
            " configure_thread_priority:=",
            configure_thread_priority,
            " canopen_thread_priority:=",
            canopen_thread_priority,
            " rpdo_dispatch_priority:=",
            rpdo_dispatch_priority,
            " gpio_watchdog_priority:=",
            gpio_watchdog_priority,
            " gpio_monitor_priority:=",
            gpio_monitor_priority,
            " canopen_thread_cpu:=",
            canopen_thread_cpu,
            " rpdo_dispatch_cpu:=",
            rpdo_dispatch_cpu,
            " gpio_watchdog_cpu:=",
            gpio_watchdog_cpu,
            " gpio_monitor_cpu:=",
            gpio_monitor_cpu,
            " pdo_motor_states_timeout_ms:=",
            pdo_motor_states_timeout_ms,
            " pdo_driver_state_timeout_ms:=",
            pdo_driver_state_timeout_ms,
            " limit_tpdo_rates:=",
            PythonExpression(
                ["'true' if '", limit_tpdo_rates, "' in ['True', 'true'] else 'false'"]
            ),
            " canopen_resync_watchdog:=",
            PythonExpression(
                ["'true' if '", canopen_resync_watchdog, "' in ['True', 'true'] else 'false'"]
            ),
            " canopen_resync_watchdog_timeout_s:=",
            canopen_resync_watchdog_timeout_s,
            " uvp_enable:=",
            PythonExpression(["'true' if '", uvp_enable, "' in ['True', 'true'] else 'false'"]),
            " e_stop_reset_flags_dir:='",
            e_stop_reset_flags_dir,
            "' e_stop_reset_require_allow_file:=",
            PythonExpression(
                [
                    "'true' if '",
                    e_stop_reset_require_allow_file,
                    "' in ['True', 'true'] else 'false'",
                ]
            ),
        ]
    )

    namespace_ext = PythonExpression(["'", namespace, "' + '/' if '", namespace, "' else ''"])

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description_content},
            {"frame_prefix": namespace_ext},
        ],
        namespace=namespace,
    )

    actions = [
        declare_common_dir_path_arg,
        declare_battery_config_path_arg,
        declare_components_config_path_arg,
        declare_robot_model_arg,  # robot_model is used by wheel_type
        declare_use_madgwick_filter_arg,
        declare_use_mag_arg,
        declare_configure_thread_priority_arg,
        declare_canopen_thread_priority_arg,
        declare_rpdo_dispatch_priority_arg,
        declare_gpio_watchdog_priority_arg,
        declare_gpio_monitor_priority_arg,
        declare_canopen_thread_cpu_arg,
        declare_rpdo_dispatch_cpu_arg,
        declare_gpio_watchdog_cpu_arg,
        declare_gpio_monitor_cpu_arg,
        declare_pdo_motor_states_timeout_ms_arg,
        declare_pdo_driver_state_timeout_ms_arg,
        declare_limit_tpdo_rates_arg,
        declare_canopen_resync_watchdog_arg,
        declare_canopen_resync_watchdog_timeout_s_arg,
        declare_uvp_enable_arg,
        declare_e_stop_reset_flags_dir_arg,
        declare_e_stop_reset_require_allow_file_arg,
        declare_wheel_type_arg,  # wheel_type is used by controller_config_path
        declare_controller_config_path_arg,
        declare_namespace_arg,
        declare_use_sim_arg,
        declare_wheel_config_path_arg,
        SetParameter(name="use_sim_time", value=use_sim),
        robot_state_pub_node,
    ]

    return LaunchDescription(actions)
