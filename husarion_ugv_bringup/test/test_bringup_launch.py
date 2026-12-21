# Copyright 2026 Husarion S.A.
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
import pathlib
import sys

import pytest
from launch import LaunchDescription, LaunchService
from launch.actions import (
    ExecuteProcess,
    IncludeLaunchDescription,
    Shutdown,
    TimerAction,
)
from launch.utilities import perform_substitutions
from launch_ros.actions import LoadComposableNodes
from launch_ros.substitutions import FindPackageShare

# bringup.launch.yaml starts battery, lights, manager and ekf from a 10 s TimerAction.
SHUTDOWN_AFTER_S = 15.0


def run_bringup(launch_arguments=None):
    # Relies on launch internals: Node.execute reaches ExecuteProcess.execute with self.cmd unperformed.
    commands = []

    def record(self, context):
        cmd = [perform_substitutions(context, part) for part in self.cmd]
        commands.append(cmd)
        return None

    with pytest.MonkeyPatch.context() as mp:
        for name in list(os.environ):
            if name.startswith("ROBOT_") or name == "SYSTEM_BUILD_VERSION":
                mp.delenv(name)
        mp.setenv("ROBOT_HW_CONFIG_CORRECT", "true")
        mp.setenv("ROBOT_MODEL_NAME", "panther")
        mp.setattr(ExecuteProcess, "execute", record)
        mp.setattr(LoadComposableNodes, "execute", lambda self, context: None)
        bringup = IncludeLaunchDescription(
            os.path.join(
                FindPackageShare("husarion_ugv_bringup").find("husarion_ugv_bringup"),
                "launch",
                "bringup.launch.yaml",
            ),
            launch_arguments=(launch_arguments or {}).items(),
        )
        ls = LaunchService()
        ls.include_launch_description(
            LaunchDescription(
                [bringup, TimerAction(period=SHUTDOWN_AFTER_S, actions=[Shutdown()])]
            )
        )
        ls.run()
    return commands


def params_files(cmd):
    return option_values(cmd, "--params-file")


@pytest.fixture(scope="module")
def commands():
    return run_bringup()


def find_node(commands, name):
    for cmd in commands:
        if f"__node:={name}" in cmd or cmd[0].endswith(f"/{name}"):
            return cmd
    raise AssertionError(
        f"{name} was not launched (nodes started by the bringup timer need it to fire within"
        f" {SHUTDOWN_AFTER_S} s)"
    )


def option_values(cmd, option):
    return [cmd[i + 1] for i, arg in enumerate(cmd[:-1]) if arg == option]


def test_key_nodes_are_recorded(commands):
    # Without this, a broken recorder makes the other tests pass on an empty list.
    for name in [
        "robot_state_publisher",
        "ros2_control_node",
        "battery_driver",
        "lights_container",
        "safety_manager",
    ]:
        find_node(commands, name)


def test_log_level_warn_reaches_nodes():
    commands = run_bringup({"log_level": "WARN"})
    find_node(commands, "safety_manager")
    cmd = find_node(commands, "ros2_control_node")
    levels = option_values(cmd, "--log-level")
    assert "WARN" in levels, cmd
    assert "rcl:=WARN" in levels, cmd


def test_battery_driver_gets_package_battery_yaml(commands):
    cmd = find_node(commands, "battery_driver")
    expected = pathlib.Path(
        FindPackageShare("husarion_ugv_battery").find("husarion_ugv_battery"),
        "config",
        "battery.yaml",
    )
    assert str(expected) in params_files(cmd), cmd


def test_every_params_file_exists(commands):
    assert commands, "bringup launched nothing"
    for cmd in commands:
        for path in params_files(cmd):
            assert os.path.isfile(path), cmd


def test_controller_overlay_reaches_ros2_control_node(tmp_path):
    overlay = tmp_path / "overlay.yaml"
    overlay.write_text(
        "/**:\n  controller_manager:\n    ros__parameters:\n      lock_memory: true\n"
    )
    commands = run_bringup({"controller_overlay_config_path": str(overlay)})
    files = params_files(find_node(commands, "ros2_control_node"))
    assert len(files) == 2, files
    with open(files[1]) as file:
        assert "lock_memory: true" in file.read()


def test_empty_common_dir_uses_package_defaults(tmp_path):
    common_dir = tmp_path / "config"
    common_dir.mkdir()
    commands = run_bringup({"common_dir_path": str(common_dir)})
    find_node(commands, "ros2_control_node")
    for cmd in commands:
        assert not any(str(common_dir) in arg for arg in cmd), cmd
        for path in params_files(cmd):
            assert os.path.isfile(path), cmd


def test_common_dir_file_overrides_only_its_default(tmp_path):
    common_dir = tmp_path / "config"
    share = FindPackageShare("husarion_ugv_controller").find("husarion_ugv_controller")
    override = common_dir / "husarion_ugv_controller" / "config" / "WH01_controller.yaml"
    override.parent.mkdir(parents=True)
    marker = "# common_dir_path override"
    override.write_text(
        pathlib.Path(share, "config", "WH01_controller.yaml").read_text() + f"\n{marker}\n"
    )
    commands = run_bringup({"common_dir_path": str(common_dir)})
    # ros2_control_node gets a rendered copy, so the content tells the file.
    files = params_files(find_node(commands, "ros2_control_node"))
    assert any(marker in pathlib.Path(file).read_text() for file in files), files
    for cmd in commands:
        assert not any(
            str(common_dir) in arg and arg != str(override) and str(override) not in arg
            for arg in cmd
        ), cmd


def test_namespace_is_pushed_with_tf():
    commands = run_bringup({"namespace": "robot", "asset_server": "True"})
    for name in [
        "robot_state_publisher",
        "ros2_control_node",
        "battery_driver",
        "ekf_filter",
        "husarion_asset_server",
    ]:
        cmd = find_node(commands, name)
        assert "__ns:=/robot" in cmd, cmd
        assert "/tf:=tf" in cmd, cmd
        assert "/tf_static:=tf_static" in cmd, cmd
    # tf_mode defaults to namespaced: no copy on the global /tf.
    with pytest.raises(AssertionError):
        find_node(commands, "tf_namespace_bridge")


def test_prefixed_tf_mode_starts_bridge_outside_the_tf_remap():
    commands = run_bringup({"namespace": "robot", "tf_mode": "prefixed"})
    cmd = find_node(commands, "tf_namespace_bridge")
    assert "__ns:=/robot" in cmd, cmd
    # With the remap the bridge would publish its prefixed copy back on /robot/tf.
    assert "/tf:=tf" not in cmd, cmd
    assert "/tf_static:=tf_static" not in cmd, cmd
    assert "/tf:=tf" in find_node(commands, "robot_state_publisher")


def test_prefixed_tf_mode_without_namespace_starts_no_bridge():
    commands = run_bringup({"tf_mode": "prefixed"})
    with pytest.raises(AssertionError):
        find_node(commands, "tf_namespace_bridge")


def test_asset_server_is_opt_in(commands):
    with pytest.raises(AssertionError):
        find_node(commands, "husarion_asset_server")
    find_node(run_bringup({"asset_server": "True"}), "husarion_asset_server")


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
