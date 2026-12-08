// Copyright 2024 Husarion S.A.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <exception>
#include <iostream>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "husarion_ugv_diagnostics/cmd_vel_source_monitor_node.hpp"
#include "husarion_ugv_diagnostics/filesystem.hpp"
#include "husarion_ugv_diagnostics/system_monitor_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto filesystem = std::make_shared<husarion_ugv_diagnostics::Filesystem>();
  auto system_monitor_node = std::make_shared<husarion_ugv_diagnostics::SystemMonitorNode>(
    "system_monitor", filesystem);
  // Same process as system_monitor, so the check costs no extra process on the robot computer.
  auto cmd_vel_source_monitor_node =
    std::make_shared<husarion_ugv_diagnostics::CmdVelSourceMonitorNode>();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(system_monitor_node);
  executor.add_node(cmd_vel_source_monitor_node);

  try {
    executor.spin();
  } catch (const std::exception & e) {
    std::cerr << "[" << system_monitor_node->get_name() << "] Caught exception: " << e.what()
              << std::endl;
  }

  std::cout << "[" << system_monitor_node->get_name() << "] Shutting down" << std::endl;
  rclcpp::shutdown();
  return 0;
}
