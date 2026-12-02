#!/usr/bin/env python3

# Copyright 2026 Husarion sp. z o.o.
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

"""Deprecated: kept for commands and tutorials that still use simulation.launch.py."""

import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo


def generate_launch_description():
    return LaunchDescription(
        [
            LogInfo(
                msg="\033[33;1msimulation.launch.py is deprecated and will be removed. Use:"
                " ros2 launch husarion_ugv_gazebo simulation.launch.yaml\033[0m"
            ),
            IncludeLaunchDescription(
                os.path.join(os.path.dirname(__file__), "simulation.launch.yaml")
            ),
        ]
    )
