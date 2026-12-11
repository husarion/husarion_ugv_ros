// Copyright 2026 Husarion S.A.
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

#include "husarion_ugv_battery/protection/uvp_parameters.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "husarion_ugv_msgs/msg/battery_protection.hpp"
#include "rclcpp/rclcpp.hpp"
#include "yaml-cpp/yaml.h"

#include "husarion_ugv_battery/battery/battery.hpp"

namespace husarion_ugv_battery
{

namespace
{

using BatteryProtectionMsg = husarion_ugv_msgs::msg::BatteryProtection;

std::string Trim(const std::string & text)
{
  const auto begin = std::find_if_not(
    text.begin(), text.end(), [](unsigned char c) { return std::isspace(c); });
  const auto end = std::find_if_not(text.rbegin(), text.rend(), [](unsigned char c) {
                     return std::isspace(c);
                   }).base();
  return begin < end ? std::string(begin, end) : std::string();
}

std::string FormatNumber(const double value)
{
  std::ostringstream stream;
  stream << value;
  return stream.str();
}

// The parameter as a number. Empty when it is unset or an empty string, error when it is not a
// number.
std::optional<double> ToNumber(const rclcpp::Parameter & parameter, std::string & error)
{
  switch (parameter.get_type()) {
    case rclcpp::ParameterType::PARAMETER_NOT_SET:
      return std::nullopt;
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      return parameter.as_double();
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      return static_cast<double>(parameter.as_int());
    case rclcpp::ParameterType::PARAMETER_STRING: {
      const auto text = Trim(parameter.as_string());
      if (text.empty()) {
        return std::nullopt;
      }
      char * end = nullptr;
      const double value = std::strtod(text.c_str(), &end);
      if (end != text.c_str() + text.size()) {
        error = "'" + text + "' is not a number";
        return std::nullopt;
      }
      return value;
    }
    default:
      error = "expected a number, got a " + parameter.get_type_name();
      return std::nullopt;
  }
}

std::optional<bool> ToBool(const rclcpp::Parameter & parameter, std::string & error)
{
  switch (parameter.get_type()) {
    case rclcpp::ParameterType::PARAMETER_NOT_SET:
      return std::nullopt;
    case rclcpp::ParameterType::PARAMETER_BOOL:
      return parameter.as_bool();
    case rclcpp::ParameterType::PARAMETER_STRING: {
      auto text = Trim(parameter.as_string());
      std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
      });
      if (text.empty()) {
        return std::nullopt;
      }
      if (text == "true") {
        return true;
      }
      if (text == "false") {
        return false;
      }
      error = "'" + text + "' is not true or false";
      return std::nullopt;
    }
    default:
      error = "expected true or false, got a " + parameter.get_type_name();
      return std::nullopt;
  }
}

class UvpParameterReader
{
public:
  UvpParameterReader(rclcpp::Node & node, std::vector<UvpNote> & notes) : node_(node), notes_(notes)
  {
  }

  rclcpp::Parameter Declare(const std::string & name, const rclcpp::ParameterValue & default_value)
  {
    return DeclareFullName("uvp." + name, default_value);
  }

  rclcpp::Parameter DeclareFullName(
    const std::string & full_name, const rclcpp::ParameterValue & default_value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    descriptor.read_only = true;
    if (!node_.has_parameter(full_name)) {
      node_.declare_parameter(full_name, default_value, descriptor);
    }
    return node_.get_parameter(full_name);
  }

  bool ReadBool(const std::string & name, const bool default_value)
  {
    const auto parameter = Declare(name, rclcpp::ParameterValue(default_value));
    std::string error;
    const auto value = ToBool(parameter, error);
    if (!error.empty()) {
      Reject(name, error, default_value ? "true" : "false");
    }
    return value.value_or(default_value);
  }

  // A number in [min, max], or one of the extra values.
  double ReadNumber(
    const std::string & name, const double default_value, const double min, const double max,
    const bool integer = false, const std::vector<double> & extra_values = {})
  {
    const auto parameter = Declare(
      name, integer ? rclcpp::ParameterValue(static_cast<int64_t>(default_value))
                    : rclcpp::ParameterValue(default_value));
    std::string error;
    const auto value = ToNumber(parameter, error);
    if (!error.empty()) {
      Reject(name, error, FormatNumber(default_value));
      return default_value;
    }
    if (!value.has_value()) {
      return default_value;
    }

    const bool extra = std::find(extra_values.begin(), extra_values.end(), value.value()) !=
                       extra_values.end();
    const bool in_range = std::isfinite(value.value()) && value.value() >= min &&
                          value.value() <= max;
    const bool whole = !integer || std::floor(value.value()) == value.value();
    if (!(extra || (in_range && whole))) {
      std::string expected = std::string(integer ? "a whole number" : "a value") + " in [" +
                             FormatNumber(min) + ", " + FormatNumber(max) + "]";
      for (const auto extra_value : extra_values) {
        expected += " or " + FormatNumber(extra_value);
      }
      Reject(
        name, FormatNumber(value.value()) + " is not " + expected, FormatNumber(default_value));
      return default_value;
    }
    return value.value();
  }

  std::string ReadString(const std::string & name, const std::string & default_value)
  {
    const auto parameter = Declare(name, rclcpp::ParameterValue(default_value));
    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
      Reject(name, "expected text, got a " + parameter.get_type_name(), "'" + default_value + "'");
      return default_value;
    }
    return parameter.as_string();
  }

  // A removed parameter: the value, if one is set, else nothing.
  std::optional<rclcpp::Parameter> ReadRemoved(const std::string & full_name)
  {
    const auto parameter = DeclareFullName(full_name, rclcpp::ParameterValue());
    if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
      return std::nullopt;
    }
    return parameter;
  }

  void RejectRemoved(const std::string & full_name, const std::string & fixed)
  {
    notes_.push_back(
      {UvpNoteLevel::ERROR,
       "Parameter " + full_name + " was removed and is ignored: " + fixed + "."});
  }

  void Reject(const std::string & name, const std::string & error, const std::string & used)
  {
    notes_.push_back(
      {UvpNoteLevel::ERROR, "Parameter uvp." + name + ": " + error + ", using " + used + "."});
  }

private:
  rclcpp::Node & node_;
  std::vector<UvpNote> & notes_;
};

}  // namespace

UvpParams DeclareUvpParameters(rclcpp::Node & node)
{
  UvpParams params;
  UvpParameterReader reader(node, params.notes);

  params.enable = reader.ReadBool("enable", true);
  params.reactions_enabled = reader.ReadBool("reactions_enabled", true);

  params.charge_asap_offset = static_cast<float>(reader.ReadNumber(
    "charge_asap_offset_v", uvp::kDefaultChargeAsapOffset, uvp::kMinChargeAsapOffset,
    uvp::kMaxChargeAsapOffset));

  {
    const auto parameter = reader.Declare("mode", rclcpp::ParameterValue(std::string("STOP")));
    auto mode = parameter.get_type() == rclcpp::ParameterType::PARAMETER_STRING
                  ? Trim(parameter.as_string())
                  : std::string();
    std::transform(mode.begin(), mode.end(), mode.begin(), [](unsigned char c) {
      return static_cast<char>(std::toupper(c));
    });
    if (mode == "SHUTDOWN") {
      params.mode = uvp::Mode::SHUTDOWN;
    } else if (mode != "STOP" && !mode.empty()) {
      reader.Reject("mode", "'" + mode + "' is not STOP or SHUTDOWN", "STOP");
    } else if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
      reader.Reject("mode", "expected STOP or SHUTDOWN", "STOP");
    }
  }

  params.aux_off_at_trip = reader.ReadBool("aux_off_at_trip", false);
  params.shutdown_hosts_timeout_s = static_cast<float>(reader.ReadNumber(
    "shutdown_hosts_timeout_s", uvp::kDefaultShutdownHostsTimeout, uvp::kMinShutdownHostsTimeout,
    uvp::kMaxShutdownHostsTimeout));
  params.hat_eeprom_path = reader.ReadString("hat_eeprom_path", uvp::kDefaultHatEepromPath);
  if (params.hat_eeprom_path.empty()) {
    params.hat_eeprom_path = uvp::kDefaultHatEepromPath;
  }
  params.latch_path = reader.ReadString("latch_path", "");

  if (const auto stop_timeout = reader.ReadRemoved("uvp.stop_timeout_min")) {
    std::string error;
    const auto value = ToNumber(stop_timeout.value(), error);
    if (value.has_value() && value.value() == uvp::kLegacyReactionsOffStopTimeoutMin) {
      params.legacy_reactions_off = true;
      params.notes.push_back(
        {UvpNoteLevel::WARN,
         "Parameter uvp.stop_timeout_min 998 turns every reaction off; use uvp.reactions_enabled "
         "false instead."});
    } else {
      reader.RejectRemoved(
        "uvp.stop_timeout_min",
        "T is fixed at " + FormatNumber(BatteryProtectionMsg::STOP_TIMEOUT_MIN) + " min");
    }
  }
  const std::vector<std::pair<std::string, std::string>> removed = {
    {"uvp.threshold_v", "the threshold comes from the HAT EEPROM or is " +
                          FormatNumber(uvp::kDefaultThreshold) + " V"},
    {"uvp.consecutive_samples", "fixed at " + FormatNumber(uvp::kConsecutiveSamples)},
    {"uvp.clear_hysteresis_v", "fixed at " + FormatNumber(uvp::kClearHysteresis) + " V"},
    {"uvp.drive_window_s", "fixed at " + FormatNumber(BatteryProtectionMsg::DRIVE_WINDOW_S) + " s"},
    {"uvp.drive_windows", "fixed at " + FormatNumber(BatteryProtectionMsg::DRIVE_WINDOWS)},
    {"uvp.charging_debounce_s", "fixed at " + FormatNumber(uvp::kChargingDebounce) + " s"},
    {"dead_battery_v", "fixed at " + FormatNumber(Battery::kDefaultDeadBatteryVoltage) + " V"},
  };
  for (const auto & [name, fixed] : removed) {
    if (reader.ReadRemoved(name)) {
      reader.RejectRemoved(name, fixed);
    }
  }

  return params;
}

std::optional<std::string> ReadTextFile(const std::string & path)
{
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    return std::nullopt;
  }
  std::ostringstream content;
  content << file.rdbuf();
  if (file.bad()) {
    return std::nullopt;
  }
  return content.str();
}

UvpThreshold ResolveUvpThreshold(
  const std::string & hat_eeprom_path,
  const std::function<std::optional<std::string>(const std::string &)> & read_file)
{
  UvpThreshold threshold;

  const auto content = read_file(hat_eeprom_path);
  if (!content.has_value()) {
    threshold.notes.push_back(
      {UvpNoteLevel::INFO, "No HAT EEPROM configuration at " + hat_eeprom_path + "."});
  } else {
    // A device tree string property ends with a NUL.
    std::string text = content.value();
    text.erase(std::remove(text.begin(), text.end(), '\0'), text.end());

    try {
      const auto root = YAML::Load(text);
      const auto value_node = root.IsMap() && root["robot"] && root["robot"].IsMap() &&
                                  root["robot"]["battery"] && root["robot"]["battery"].IsMap()
                                ? root["robot"]["battery"]["uvp_threshold_v"]
                                : YAML::Node();
      if (!value_node || value_node.IsNull()) {
        threshold.notes.push_back(
          {UvpNoteLevel::INFO,
           std::string("HAT EEPROM has no ") + uvp::kEepromThresholdKey + " key."});
      } else {
        const double value = value_node.as<double>();
        if (std::isfinite(value) && value >= uvp::kMinThreshold && value <= uvp::kMaxThreshold) {
          threshold.value = static_cast<float>(value);
          threshold.source = "eeprom";
          return threshold;
        }
        threshold.notes.push_back(
          {UvpNoteLevel::ERROR, std::string("HAT EEPROM ") + uvp::kEepromThresholdKey + " " +
                                  FormatNumber(value) + " V is not in [" +
                                  FormatNumber(uvp::kMinThreshold) + ", " +
                                  FormatNumber(uvp::kMaxThreshold) + "] V, ignored."});
      }
    } catch (const YAML::Exception & e) {
      threshold.notes.push_back(
        {UvpNoteLevel::ERROR,
         std::string("HAT EEPROM ") + uvp::kEepromThresholdKey + " cannot be read: " + e.what()});
    }
  }

  threshold.value = uvp::kDefaultThreshold;
  threshold.source = "default";
  return threshold;
}

}  // namespace husarion_ugv_battery
