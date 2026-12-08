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
from typing import Iterable, Set

from ament_index_python.packages import get_package_share_directory
from launch.logging import get_logger

_logger = get_logger("husarion_ugv_utils.config_file")
_reported: Set[str] = set()


def resolve(
    common_dir: str,
    package: str,
    path: str,
    companions: Iterable[str] = (),
    legacy: Iterable[str] = (),
) -> str:
    """
    Resolve a driver config file: the override in the common config directory, else the default.

    The override is <common_dir>/<package>/<path>, the default <package share>/<path>. An empty
    common_dir always gives the default. An override is used only when every companion
    (<common_dir>/<package>/<companion>) exists too, for files that name each other by relative
    path. A file at an old name in legacy (<common_dir>/<package>/<legacy>) is no longer read; it
    gets a warning when there is no override, because its settings would be lost silently.
    Launch files call it through $(eval ...).
    """
    if common_dir:
        override = os.path.join(common_dir, package, path)
        required = [override] + [os.path.join(common_dir, package, c) for c in companions]
        if all(os.path.isfile(file) for file in required):
            if override not in _reported:
                _reported.add(override)
                _logger.info(f"Using the override {override}")
            return override
        for old in legacy:
            stale = os.path.join(common_dir, package, old)
            if os.path.isfile(stale) and stale not in _reported:
                _reported.add(stale)
                _logger.warning(
                    f"{stale} is no longer read, the defaults are used instead. "
                    f"Move its settings to {override}"
                )
    return os.path.join(get_package_share_directory(package), path)
