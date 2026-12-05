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

#include "husarion_ugv_diagnostics/system_monitor_node.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <cppuprofile/uprofile.h>

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>

#include "husarion_ugv_msgs/msg/system_status.hpp"

#include "husarion_ugv_diagnostics/filesystem.hpp"
#include "husarion_ugv_diagnostics/system_monitor_parameters.hpp"
#include "husarion_ugv_diagnostics/types.hpp"
#include "husarion_ugv_utils/common_utilities.hpp"
#include "husarion_ugv_utils/ros_utils.hpp"

namespace husarion_ugv_diagnostics
{

std::vector<CpuTimes> ParseProcStat(const std::string & proc_stat)
{
  // Fields: user nice system idle iowait irq softirq steal guest guest_nice. guest and guest_nice
  // are already included in user and nice, so they are not summed.
  constexpr std::size_t kIdleField = 3;
  constexpr std::size_t kSummedFields = 8;

  std::vector<CpuTimes> cores;
  std::istringstream stream(proc_stat);
  std::string line;
  while (std::getline(stream, line)) {
    if (
      line.rfind("cpu", 0) != 0 || line.size() < 4 ||
      !std::isdigit(static_cast<unsigned char>(line[3]))) {
      continue;
    }

    std::istringstream fields(line.substr(line.find(' ') + 1));
    CpuTimes times{0, 0};
    std::uint64_t value;
    for (std::size_t i = 0; i < kSummedFields && fields >> value; ++i) {
      if (i == kIdleField) {
        times.idle = value;
      }
      times.total += value;
    }
    cores.push_back(times);
  }

  return cores;
}

std::optional<float> ComputeCoreUsage(const CpuTimes & previous, const CpuTimes & current)
{
  // iowait may decrease (proc_stat(5)), so the total can go backwards too.
  if (current.total <= previous.total) {
    return std::nullopt;
  }

  const auto total_delta = current.total - previous.total;
  const auto idle_delta = std::min(
    current.idle > previous.idle ? current.idle - previous.idle : 0, total_delta);

  return 100.0f * static_cast<float>(total_delta - idle_delta) / static_cast<float>(total_delta);
}

SystemMonitorNode::SystemMonitorNode(
  const std::string & node_name, FilesystemInterface::SharedPtr filesystem,
  const rclcpp::NodeOptions & options)
: rclcpp::Node(node_name, options), filesystem_(filesystem), diagnostic_updater_(this)
{
  RCLCPP_INFO(this->get_logger(), "Initializing.");

  param_listener_ =
    std::make_shared<system_monitor::ParamListener>(this->get_node_parameters_interface());
  params_ = param_listener_->get_params();

  system_status_publisher_ = this->create_publisher<husarion_ugv_msgs::msg::SystemStatus>(
    "system_status", 10);

  last_status_ = GetSystemStatus();

  const auto timer_interval_ms = static_cast<long long>(1000.0 / params_.publish_frequency);

  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(timer_interval_ms),
    std::bind(&SystemMonitorNode::TimerCallback, this));

  diagnostic_updater_.setHardwareID("Built In Computer");
  diagnostic_updater_.add("OS status", this, &SystemMonitorNode::DiagnoseSystem);

  RCLCPP_INFO(this->get_logger(), "Initialized successfully.");
}

void SystemMonitorNode::TimerCallback()
{
  last_status_ = GetSystemStatus();
  auto message = SystemStatusToMessage(last_status_);

  system_status_publisher_->publish(message);
}

SystemStatus SystemMonitorNode::GetSystemStatus()
{
  SystemStatus status;

  status.core_usages = GetCoresUsages();
  status.cpu_mean_usage = GetCPUMeanUsage(status.core_usages);
  status.cpu_temperature = GetCPUTemperature();
  status.ram_usage = GetRAMUsage();
  status.disk_usage = GetDiskUsage();

  return status;
}

std::vector<float> SystemMonitorNode::GetCoresUsages()
{
  std::vector<CpuTimes> cpu_times;
  try {
    cpu_times = ParseProcStat(filesystem_->ReadFile(kProcStatPath));
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "An exception occurred while reading CPU usage: " << e.what());
    return {};
  }

  // The first sample, or a core going on/offline, restarts from the counters since boot.
  if (cpu_times.size() != last_cpu_times_.size()) {
    last_cpu_times_.assign(cpu_times.size(), CpuTimes{0, 0});
    last_core_usages_.assign(cpu_times.size(), 0.0f);
  }

  for (std::size_t i = 0; i < cpu_times.size(); ++i) {
    const auto usage = ComputeCoreUsage(last_cpu_times_[i], cpu_times[i]);
    if (usage) {
      last_core_usages_[i] = husarion_ugv_utils::common_utilities::SetPrecision(*usage, 2);
    }
    last_cpu_times_[i] = cpu_times[i];
  }

  return last_core_usages_;
}

float SystemMonitorNode::GetCPUMeanUsage(const std::vector<float> & usages) const
{
  if (usages.empty()) {
    return std::numeric_limits<float>::quiet_NaN();
  }

  double sum = 0.0;
  for (const auto usage : usages) {
    if (usage < 0.0f || usage > 100.0f) {
      RCLCPP_WARN_STREAM_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "CPU core usage " << usage << " is outside [0.0, 100.0], clamping.");
    }
    sum += std::clamp(usage, 0.0f, 100.0f);
  }

  auto mean_usage = husarion_ugv_utils::common_utilities::SetPrecision(sum / usages.size(), 2);

  return mean_usage;
}

float SystemMonitorNode::GetCPUTemperature() const
{
  float temperature = std::numeric_limits<float>::quiet_NaN();

  try {
    const auto temperature_str = filesystem_->ReadFile(params_.cpu_temp_file_path);
    temperature = husarion_ugv_utils::common_utilities::SetPrecision(
      std::stof(temperature_str) / 1000.0, 2);
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(
      this->get_logger(), "An exception occurred while reading CPU temperature: " << e.what());
  }

  return temperature;
}

float SystemMonitorNode::GetRAMUsage() const
{
  float ram_usage = std::numeric_limits<float>::quiet_NaN();

  try {
    int total = 0, free = 0, available = 0;
    uprofile::getSystemMemory(total, available, free);
    ram_usage = husarion_ugv_utils::common_utilities::CountPercentage(total - available, total);
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "An exception occurred while reading RAM usage: " << e.what());
  }

  return ram_usage;
}

float SystemMonitorNode::GetDiskUsage() const
{
  float disk_usage = std::numeric_limits<float>::quiet_NaN();

  try {
    const auto capacity = filesystem_->GetSpaceCapacity(kRootDirectory);
    const auto available = filesystem_->GetSpaceAvailable(kRootDirectory);
    disk_usage = husarion_ugv_utils::common_utilities::CountPercentage(
      capacity - available, capacity);
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(
      this->get_logger(), "An exception occurred while reading disk usage: " << e.what());
  }

  return disk_usage;
}

husarion_ugv_msgs::msg::SystemStatus SystemMonitorNode::SystemStatusToMessage(
  const SystemStatus & status)
{
  husarion_ugv_msgs::msg::SystemStatus message;

  message.header.stamp = this->get_clock()->now();
  message.cpu_percent = status.core_usages;
  message.avg_load_percent = status.cpu_mean_usage;
  message.cpu_temp = status.cpu_temperature;
  message.ram_usage_percent = status.ram_usage;
  message.disc_usage_percent = status.disk_usage;

  return message;
}

void SystemMonitorNode::DiagnoseSystem(diagnostic_updater::DiagnosticStatusWrapper & status)
{
  params_ = param_listener_->get_params();
  DiagnoseSystemStatus(last_status_, status);
}

void SystemMonitorNode::DiagnoseSystemStatus(
  const SystemStatus & system_status, diagnostic_updater::DiagnosticStatusWrapper & status) const
{
  auto error_level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  std::string message = "System parameters are within acceptable limits.";

  struct LimitedValue
  {
    std::string key;
    float value;
    double warn_threshold;
  };

  // A list, not a map keyed on the threshold: RAM and disk share the same 90 % default, and the
  // map dropped the disk entry, so a full disk never warned.
  const std::vector<LimitedValue> limited_values = {
    {"CPU usage (%)", system_status.cpu_mean_usage, params_.cpu_usage_warn_threshold},
    {"CPU temperature (°C)", system_status.cpu_temperature, params_.cpu_temperature_warn_threshold},
    {"RAM memory usage (%)", system_status.ram_usage, params_.ram_usage_warn_threshold},
    {"Disk memory usage (%)", system_status.disk_usage, params_.disk_usage_warn_threshold},
  };

  for (const auto & limited_value : limited_values) {
    status.add(limited_value.key, limited_value.value);
  }

  // Values only. The mean hides a single busy core, which is what a pinned thread can saturate.
  for (std::size_t i = 0; i < system_status.core_usages.size(); ++i) {
    status.add("CPU core " + std::to_string(i) + " usage (%)", system_status.core_usages[i]);
  }

  for (const auto & limited_value : limited_values) {
    if (std::isnan(limited_value.value)) {
      message = "Detected system parameter with unknown value.";
      error_level = diagnostic_updater::DiagnosticStatusWrapper::ERROR;
      break;
    } else if (limited_value.value > limited_value.warn_threshold) {
      message = "At least one system parameter is above the warning threshold.";
      error_level = diagnostic_updater::DiagnosticStatusWrapper::WARN;
    }
  }

  status.summary(error_level, message);
}

}  // namespace husarion_ugv_diagnostics
