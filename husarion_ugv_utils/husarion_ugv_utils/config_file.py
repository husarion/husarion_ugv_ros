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
from typing import Iterable, List, Sequence, Set

from ament_index_python.packages import get_package_share_directory
from launch.launch_context import LaunchContext
from launch.logging import get_logger
from launch.some_substitutions_type import SomeSubstitutionsType
from launch.substitution import Substitution
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

_logger = get_logger("husarion_ugv_utils.config_file")
_reported: Set[str] = set()


def _join(context: LaunchContext, parts: Sequence[List[Substitution]]) -> str:
    return os.path.join(*(perform_substitutions(context, part) for part in parts))


class ConfigFile(Substitution):
    """
    Resolve a driver config file: the override in the common config directory, else the default.

    The override is <common_dir>/<package>/<path>, the default <package share>/<path>. An empty
    common_dir always gives the default. An override is used only when every companion
    (<common_dir>/<package>/<companion>) exists too, for files that name each other by relative
    path.
    """

    def __init__(
        self,
        common_dir: SomeSubstitutionsType,
        package: SomeSubstitutionsType,
        path: Iterable[SomeSubstitutionsType],
        companions: Iterable[Iterable[SomeSubstitutionsType]] = (),
    ) -> None:
        super().__init__()
        self._common_dir = normalize_to_list_of_substitutions(common_dir)
        self._package = normalize_to_list_of_substitutions(package)
        self._path = [normalize_to_list_of_substitutions(part) for part in path]
        self._companions = [
            [normalize_to_list_of_substitutions(part) for part in companion]
            for companion in companions
        ]

    def describe(self) -> str:
        return "ConfigFile(package={}, path={})".format(
            " + ".join(s.describe() for s in self._package),
            ", ".join(" + ".join(s.describe() for s in part) for part in self._path),
        )

    def perform(self, context: LaunchContext) -> str:
        common_dir = perform_substitutions(context, self._common_dir)
        package = perform_substitutions(context, self._package)
        path = _join(context, self._path)
        if common_dir:
            override = os.path.join(common_dir, package, path)
            required = [override] + [
                os.path.join(common_dir, package, _join(context, companion))
                for companion in self._companions
            ]
            if all(os.path.isfile(file) for file in required):
                if override not in _reported:
                    _reported.add(override)
                    _logger.info(f"Using the override {override}")
                return override
        return os.path.join(get_package_share_directory(package), path)
