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
from husarion_ugv_utils.config_file import resolve

from husarion_ugv_utils import config_file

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


def test_empty_common_dir_gives_default(share):
    assert resolve("", PACKAGE, "config/a.yaml") == os.path.join(share, "config", "a.yaml")


def test_missing_override_gives_default(share, common):
    os.makedirs(common)
    assert resolve(common, PACKAGE, "config/a.yaml") == os.path.join(share, "config", "a.yaml")


def test_override_wins(share, common):
    write(os.path.join(common, PACKAGE, "config", "a.yaml"))
    assert resolve(common, PACKAGE, "config/a.yaml") == os.path.join(
        common, PACKAGE, "config", "a.yaml"
    )


def test_directory_is_not_an_override(share, common):
    os.makedirs(os.path.join(common, PACKAGE, "config", "a.yaml"))
    assert resolve(common, PACKAGE, "config/a.yaml") == os.path.join(share, "config", "a.yaml")


def test_override_without_companion_gives_default(share, common):
    write(os.path.join(common, PACKAGE, "bt", "project.btproj"))
    assert resolve(common, PACKAGE, "bt/project.btproj", ["bt/tree.xml"]) == os.path.join(
        share, "bt", "project.btproj"
    )


def test_override_with_companion(share, common):
    write(os.path.join(common, PACKAGE, "bt", "project.btproj"))
    write(os.path.join(common, PACKAGE, "bt", "tree.xml"))
    assert resolve(common, PACKAGE, "bt/project.btproj", ["bt/tree.xml"]) == os.path.join(
        common, PACKAGE, "bt", "project.btproj"
    )


@pytest.fixture
def warnings(monkeypatch):
    seen = []
    monkeypatch.setattr(config_file._logger, "warning", seen.append)
    return seen


def test_legacy_file_warns_and_gives_default(share, common, warnings):
    write(os.path.join(common, PACKAGE, "config", "old.yaml"))
    assert resolve(common, PACKAGE, "config/new.yaml", legacy=["config/old.yaml"]) == os.path.join(
        share, "config", "new.yaml"
    )
    assert len(warnings) == 1 and "old.yaml is no longer read" in warnings[0]


def test_legacy_file_ignored_when_override_exists(share, common, warnings):
    write(os.path.join(common, PACKAGE, "config", "old.yaml"))
    write(os.path.join(common, PACKAGE, "config", "new.yaml"))
    assert resolve(common, PACKAGE, "config/new.yaml", legacy=["config/old.yaml"]) == os.path.join(
        common, PACKAGE, "config", "new.yaml"
    )
    assert warnings == []
