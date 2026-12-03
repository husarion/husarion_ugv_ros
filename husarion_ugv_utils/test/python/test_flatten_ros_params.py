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
import subprocess
import sys

import yaml

SCRIPT = os.path.join(os.path.dirname(__file__), "..", "..", "scripts", "flatten_ros_params")


def flatten(tmp_path, content):
    source = tmp_path / "params.yaml"
    source.write_text(content)
    result = subprocess.run(
        [sys.executable, SCRIPT, str(source)], capture_output=True, text=True, check=False
    )
    return result, str(source)


def load(path):
    with open(path) as file:
        text = file.read()
    return yaml.safe_load(text), text


def test_selectable_file_is_passed_as_it_is(tmp_path):
    result, source = flatten(
        tmp_path,
        "/**:\n"
        "  ros__parameters:\n"
        "    use_sim_time: false\n"
        "  imu_broadcaster:\n"
        "    ros__parameters:\n"
        "      a: 1\n"
        "/robot/drive_controller:\n"
        "  ros__parameters:\n"
        "    b: 2\n",
    )
    assert result.returncode == 0
    assert result.stdout == source


def test_empty_file_is_passed_as_it_is(tmp_path):
    result, source = flatten(tmp_path, "# only a comment\n")
    assert result.returncode == 0
    assert result.stdout == source


def test_nested_namespace_becomes_full_names(tmp_path):
    result, source = flatten(
        tmp_path,
        "/robot:\n"
        "  imu_broadcaster:\n"
        "    ros__parameters:\n"
        "      a: 1\n"
        "  controller_manager:\n"
        "    ros__parameters:\n"
        "      b: 2\n",
    )
    assert result.returncode == 0
    assert result.stdout != source
    params, _ = load(result.stdout)
    assert params == {
        "/robot/imu_broadcaster": {"ros__parameters": {"a": 1}},
        "/robot/controller_manager": {"ros__parameters": {"b": 2}},
    }


def test_name_without_leading_slash_gets_one(tmp_path):
    result, _ = flatten(tmp_path, "robot/imu_broadcaster:\n  ros__parameters:\n    a: 1\n")
    params, _ = load(result.stdout)
    assert params == {"/robot/imu_broadcaster": {"ros__parameters": {"a": 1}}}


def test_node_with_child_nodes_is_split(tmp_path):
    result, _ = flatten(
        tmp_path,
        "/robot:\n"
        "  ros__parameters:\n"
        "    a: 1\n"
        "  imu_broadcaster:\n"
        "    ros__parameters:\n"
        "      b: 2\n",
    )
    params, _ = load(result.stdout)
    assert params == {
        "/robot": {"ros__parameters": {"a": 1}},
        "/robot/imu_broadcaster": {"ros__parameters": {"b": 2}},
    }


def test_namespace_below_the_wildcard_is_joined(tmp_path):
    result, _ = flatten(tmp_path, "/**:\n  robot/imu:\n    ros__parameters:\n      a: 1\n")
    params, _ = load(result.stdout)
    assert params == {"/**/robot/imu": {"ros__parameters": {"a": 1}}}


def test_blocks_of_one_node_are_merged_later_winning(tmp_path):
    result, _ = flatten(
        tmp_path,
        "/robot/imu_broadcaster:\n"
        "  ros__parameters:\n"
        "    a: 1\n"
        "    nested: {x: 1, y: 2}\n"
        "/robot:\n"
        "  imu_broadcaster:\n"
        "    ros__parameters:\n"
        "      b: 2\n"
        "      nested: {y: 3}\n",
    )
    params, _ = load(result.stdout)
    assert params == {
        "/robot/imu_broadcaster": {"ros__parameters": {"a": 1, "nested": {"x": 1, "y": 3}, "b": 2}}
    }


def test_values_keep_their_text_and_quoting(tmp_path):
    # rcl types a scalar by its text, not by YAML 1.1 rules, so a re-dump must not change it.
    result, _ = flatten(
        tmp_path,
        "/robot:\n"
        "  imu_broadcaster:\n"
        "    ros__parameters:\n"
        '      exponent: "1e3"\n'
        "      letter: 'y'\n"
        "      clock: 1:30\n"
        '      not_a_number: "nan"\n',
    )
    _, text = load(result.stdout)
    assert 'exponent: "1e3"' in text
    assert "letter: 'y'" in text
    assert "clock: 1:30" in text
    assert 'not_a_number: "nan"' in text


def test_value_that_is_neither_node_nor_namespace_fails(tmp_path):
    result, _ = flatten(tmp_path, "/robot:\n  x: 1\n")
    assert result.returncode == 1
    assert "'/robot/x' is neither a node nor a namespace" in result.stderr
