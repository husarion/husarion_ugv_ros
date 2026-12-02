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

import pytest
from husarion_ugv_utils.config_file import ConfigFile
from launch import LaunchContext
from launch.substitutions import LaunchConfiguration, PythonExpression

PACKAGE = "fake_pkg"


def write(path, content="x"):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(content)


@pytest.fixture
def share(tmp_path, monkeypatch):
    prefix = tmp_path / "prefix"
    write(str(prefix / "share" / "ament_index" / "resource_index" / "packages" / PACKAGE), "")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
    return str(prefix / "share" / PACKAGE)


@pytest.fixture
def common(tmp_path):
    return str(tmp_path / "config")


def resolve(substitution, **launch_configurations):
    context = LaunchContext()
    context.launch_configurations.update(launch_configurations)
    return substitution.perform(context)


def test_empty_common_dir_gives_default(share):
    assert resolve(ConfigFile("", PACKAGE, ["config", "a.yaml"])) == os.path.join(
        share, "config", "a.yaml"
    )


def test_missing_override_gives_default(share, common):
    os.makedirs(common)
    assert resolve(ConfigFile(common, PACKAGE, ["config", "a.yaml"])) == os.path.join(
        share, "config", "a.yaml"
    )


def test_override_wins(share, common):
    write(os.path.join(common, PACKAGE, "config", "a.yaml"))
    assert resolve(ConfigFile(common, PACKAGE, ["config", "a.yaml"])) == os.path.join(
        common, PACKAGE, "config", "a.yaml"
    )


def test_directory_is_not_an_override(share, common):
    os.makedirs(os.path.join(common, PACKAGE, "config", "a.yaml"))
    assert resolve(ConfigFile(common, PACKAGE, ["config", "a.yaml"])) == os.path.join(
        share, "config", "a.yaml"
    )


def test_override_without_companion_gives_default(share, common):
    write(os.path.join(common, PACKAGE, "bt", "project.btproj"))
    substitution = ConfigFile(common, PACKAGE, ["bt", "project.btproj"], [["bt", "tree.xml"]])
    assert resolve(substitution) == os.path.join(share, "bt", "project.btproj")


def test_override_with_companion(share, common):
    write(os.path.join(common, PACKAGE, "bt", "project.btproj"))
    write(os.path.join(common, PACKAGE, "bt", "tree.xml"))
    substitution = ConfigFile(common, PACKAGE, ["bt", "project.btproj"], [["bt", "tree.xml"]])
    assert resolve(substitution) == os.path.join(common, PACKAGE, "bt", "project.btproj")


def test_substitutions_resolved_at_launch(share, common):
    write(os.path.join(common, PACKAGE, "config", "lynx.yaml"))
    substitution = ConfigFile(
        LaunchConfiguration("common_dir_path"),
        PACKAGE,
        ["config", PythonExpression(["'", LaunchConfiguration("model"), ".yaml'"])],
    )
    assert resolve(substitution, common_dir_path=common, model="lynx") == os.path.join(
        common, PACKAGE, "config", "lynx.yaml"
    )
    assert resolve(substitution, common_dir_path=common, model="panther") == os.path.join(
        share, "config", "panther.yaml"
    )
