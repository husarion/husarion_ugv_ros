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

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "rclcpp/rclcpp.hpp"

#include "husarion_ugv_battery/protection/uvp_parameters.hpp"

using husarion_ugv_battery::UvpNoteLevel;
using husarion_ugv_battery::UvpParams;

namespace uvp = husarion_ugv_battery::uvp;

class TestUvpParameters : public testing::Test
{
protected:
  UvpParams Read(const std::vector<rclcpp::Parameter> & overrides)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    auto node = std::make_shared<rclcpp::Node>("uvp_parameters_test", options);
    return husarion_ugv_battery::DeclareUvpParameters(*node);
  }

  static bool HasError(
    const std::vector<husarion_ugv_battery::UvpNote> & notes, const std::string & text)
  {
    for (const auto & note : notes) {
      if (note.level == UvpNoteLevel::ERROR && note.text.find(text) != std::string::npos) {
        return true;
      }
    }
    return false;
  }
};

TEST_F(TestUvpParameters, Defaults)
{
  const auto params = Read({});
  EXPECT_TRUE(params.enable);
  EXPECT_TRUE(params.reactions_enabled);
  EXPECT_FALSE(params.ReactionsOffByConfig());
  EXPECT_FLOAT_EQ(1.3f, params.charge_asap_offset);
  EXPECT_EQ(10, params.consecutive_samples);
  EXPECT_FLOAT_EQ(0.5f, params.clear_hysteresis);
  EXPECT_EQ(uvp::Mode::STOP, params.mode);
  EXPECT_FALSE(params.aux_off_at_trip);
  EXPECT_FLOAT_EQ(10.0f, params.shutdown_hosts_timeout_s);
  EXPECT_FLOAT_EQ(5.0f, params.charging_debounce_s);
  EXPECT_EQ("/proc/device-tree/hat/custom_0", params.hat_eeprom_path);
  EXPECT_EQ("", params.latch_path);
  EXPECT_TRUE(params.notes.empty());
}

TEST_F(TestUvpParameters, TypedValues)
{
  const auto params = Read({
    rclcpp::Parameter("uvp.enable", true),
    rclcpp::Parameter("uvp.reactions_enabled", false),
    rclcpp::Parameter("uvp.charge_asap_offset_v", 1.0),
    rclcpp::Parameter("uvp.mode", "SHUTDOWN"),
    rclcpp::Parameter("uvp.aux_off_at_trip", true),
    rclcpp::Parameter("uvp.shutdown_hosts_timeout_s", 3.0),
    rclcpp::Parameter("uvp.latch_path", "/run/uvp_latch"),
  });
  EXPECT_TRUE(params.enable);
  EXPECT_FALSE(params.reactions_enabled);
  EXPECT_FLOAT_EQ(1.0f, params.charge_asap_offset);
  EXPECT_EQ(uvp::Mode::SHUTDOWN, params.mode);
  EXPECT_TRUE(params.aux_off_at_trip);
  EXPECT_FLOAT_EQ(3.0f, params.shutdown_hosts_timeout_s);
  EXPECT_EQ("/run/uvp_latch", params.latch_path);
  EXPECT_TRUE(params.notes.empty());
}

// Launch arguments arrive as text.
TEST_F(TestUvpParameters, TextValues)
{
  const auto params = Read({
    rclcpp::Parameter("uvp.enable", "True"),
    rclcpp::Parameter("uvp.reactions_enabled", "False"),
    rclcpp::Parameter("uvp.charge_asap_offset_v", " 2 "),
    rclcpp::Parameter("uvp.mode", "shutdown"),
    rclcpp::Parameter("uvp.aux_off_at_trip", "false"),
  });
  EXPECT_TRUE(params.enable);
  EXPECT_FALSE(params.reactions_enabled);
  EXPECT_FLOAT_EQ(2.0f, params.charge_asap_offset);
  EXPECT_EQ(uvp::Mode::SHUTDOWN, params.mode);
  EXPECT_FALSE(params.aux_off_at_trip);
  EXPECT_TRUE(params.notes.empty());
}

TEST_F(TestUvpParameters, InvalidValuesKeepTheDefaults)
{
  const auto params = Read({
    rclcpp::Parameter("uvp.reactions_enabled", "maybe"),
    rclcpp::Parameter("uvp.charge_asap_offset_v", 0.1),
    rclcpp::Parameter("uvp.mode", "HALT"),
    rclcpp::Parameter("uvp.aux_off_at_trip", "maybe"),
    rclcpp::Parameter("uvp.shutdown_hosts_timeout_s", 31.0),
  });
  EXPECT_TRUE(params.reactions_enabled);
  EXPECT_FLOAT_EQ(uvp::kDefaultChargeAsapOffset, params.charge_asap_offset);
  EXPECT_EQ(uvp::Mode::STOP, params.mode);
  EXPECT_FALSE(params.aux_off_at_trip);
  EXPECT_FLOAT_EQ(uvp::kDefaultShutdownHostsTimeout, params.shutdown_hosts_timeout_s);
  for (const auto * name :
       {"reactions_enabled", "charge_asap_offset_v", "mode", "aux_off_at_trip",
        "shutdown_hosts_timeout_s"}) {
    EXPECT_TRUE(HasError(params.notes, std::string("uvp.") + name)) << name;
  }
}

TEST_F(TestUvpParameters, RemovedSafetyParametersAreIgnoredWithAnError)
{
  const auto params = Read({
    rclcpp::Parameter("uvp.threshold_v", 30.0),
    rclcpp::Parameter("uvp.consecutive_samples", 1),
    rclcpp::Parameter("uvp.clear_hysteresis_v", "0.2"),
    rclcpp::Parameter("uvp.stop_timeout_min", 60),
    rclcpp::Parameter("uvp.drive_window_s", 300.0),
    rclcpp::Parameter("uvp.drive_windows", 10),
    rclcpp::Parameter("uvp.charging_debounce_s", 30.0),
    rclcpp::Parameter("dead_battery_v", 24.0),
  });
  EXPECT_EQ(uvp::kConsecutiveSamples, params.consecutive_samples);
  EXPECT_FLOAT_EQ(uvp::kClearHysteresis, params.clear_hysteresis);
  EXPECT_FLOAT_EQ(uvp::kChargingDebounce, params.charging_debounce_s);
  EXPECT_FALSE(params.ReactionsOffByConfig());
  for (const auto * name :
       {"uvp.threshold_v", "uvp.consecutive_samples", "uvp.clear_hysteresis_v",
        "uvp.stop_timeout_min", "uvp.drive_window_s", "uvp.drive_windows",
        "uvp.charging_debounce_s", "dead_battery_v"}) {
    EXPECT_TRUE(HasError(params.notes, std::string("Parameter ") + name + " was removed")) << name;
  }
}

TEST_F(TestUvpParameters, ReactionsOffByTheBoolOrTheLegacyStopTimeout)
{
  EXPECT_TRUE(Read({rclcpp::Parameter("uvp.reactions_enabled", false)}).ReactionsOffByConfig());
  EXPECT_TRUE(Read({rclcpp::Parameter("uvp.stop_timeout_min", 998)}).ReactionsOffByConfig());
  EXPECT_TRUE(Read({rclcpp::Parameter("uvp.stop_timeout_min", "998")}).ReactionsOffByConfig());
  EXPECT_FALSE(Read({rclcpp::Parameter("uvp.stop_timeout_min", 997)}).ReactionsOffByConfig());
  EXPECT_FALSE(Read({rclcpp::Parameter("uvp.reactions_enabled", "true")}).ReactionsOffByConfig());
}

TEST_F(TestUvpParameters, LegacyStopTimeoutIsAWarningNotAnError)
{
  const auto params = Read({rclcpp::Parameter("uvp.stop_timeout_min", 998)});
  ASSERT_EQ(1u, params.notes.size());
  EXPECT_EQ(UvpNoteLevel::WARN, params.notes.front().level);
}

class TestUvpThreshold : public testing::Test
{
protected:
  std::optional<std::string> ReadFile(const std::string & path)
  {
    read_paths_.push_back(path);
    const auto it = files_.find(path);
    if (it == files_.end()) {
      return std::nullopt;
    }
    return it->second;
  }

  husarion_ugv_battery::UvpThreshold Resolve()
  {
    return husarion_ugv_battery::ResolveUvpThreshold(
      kEeprom, [this](const std::string & path) { return ReadFile(path); });
  }

  static bool Has(
    const husarion_ugv_battery::UvpThreshold & threshold, const UvpNoteLevel level,
    const std::string & text)
  {
    for (const auto & note : threshold.notes) {
      if (note.level == level && note.text.find(text) != std::string::npos) {
        return true;
      }
    }
    return false;
  }

  static constexpr char kEeprom[] = "/proc/device-tree/hat/custom_0";
  std::map<std::string, std::string> files_;
  std::vector<std::string> read_paths_;
};

TEST_F(TestUvpThreshold, EepromWinsOverDefault)
{
  // A device tree string property ends with a NUL.
  files_[kEeprom] = std::string("robot:\n  model: LNX\n  battery:\n    uvp_threshold_v: 30.2\n") +
                    '\0';
  const auto threshold = Resolve();
  EXPECT_FLOAT_EQ(30.2f, threshold.value);
  EXPECT_EQ("eeprom", threshold.source);
  EXPECT_TRUE(threshold.notes.empty());
}

TEST_F(TestUvpThreshold, MissingFileIsDefaultWithInfo)
{
  const auto threshold = Resolve();
  EXPECT_FLOAT_EQ(32.5f, threshold.value);
  EXPECT_EQ("default", threshold.source);
  EXPECT_TRUE(Has(threshold, UvpNoteLevel::INFO, "No HAT EEPROM"));
}

TEST_F(TestUvpThreshold, MissingKeyIsDefaultWithInfo)
{
  files_[kEeprom] = "robot:\n  model: PTH\n";
  const auto threshold = Resolve();
  EXPECT_EQ("default", threshold.source);
  EXPECT_TRUE(Has(threshold, UvpNoteLevel::INFO, "robot.battery.uvp_threshold_v"));
}

TEST_F(TestUvpThreshold, InvalidEepromValueIsDefaultWithError)
{
  for (const auto * value : {"abc", "40.0", "27.0", ".nan"}) {
    files_[kEeprom] = std::string("robot:\n  battery:\n    uvp_threshold_v: ") + value + "\n";
    const auto threshold = Resolve();
    EXPECT_FLOAT_EQ(32.5f, threshold.value) << value;
    EXPECT_EQ("default", threshold.source) << value;
    EXPECT_TRUE(Has(threshold, UvpNoteLevel::ERROR, "uvp_threshold_v")) << value;
  }
}

TEST_F(TestUvpThreshold, ReadsOnlyTheHatEeprom)
{
  const auto threshold = Resolve();
  EXPECT_EQ("default", threshold.source);
  ASSERT_FALSE(read_paths_.empty());
  for (const auto & path : read_paths_) {
    EXPECT_EQ(kEeprom, path);
  }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
