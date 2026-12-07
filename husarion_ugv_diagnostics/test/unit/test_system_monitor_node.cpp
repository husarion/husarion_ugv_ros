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

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>

#include "husarion_ugv_diagnostics/filesystem.hpp"
#include "husarion_ugv_diagnostics/system_monitor_node.hpp"

class MockFilesystem : public husarion_ugv_diagnostics::FilesystemInterface
{
public:
  MOCK_METHOD(
    uintmax_t, GetSpaceCapacity, (const std::string & filesystem_path), (const, override));

  MOCK_METHOD(
    uintmax_t, GetSpaceAvailable, (const std::string & filesystem_path), (const, override));

  MOCK_METHOD(std::string, ReadFile, (const std::string & file_path), (const, override));
};

class SystemMonitorNodeWrapper : public husarion_ugv_diagnostics::SystemMonitorNode
{
public:
  SystemMonitorNodeWrapper(husarion_ugv_diagnostics::FilesystemInterface::SharedPtr filesystem)
  : husarion_ugv_diagnostics::SystemMonitorNode("test_system_statics", filesystem)
  {
  }

  husarion_ugv_diagnostics::SystemStatus GetSystemStatus()
  {
    return husarion_ugv_diagnostics::SystemMonitorNode::GetSystemStatus();
  }

  std::vector<float> GetCoresUsages()
  {
    return husarion_ugv_diagnostics::SystemMonitorNode::GetCoresUsages();
  }

  float GetCPUMeanUsage(const std::vector<float> & usages) const
  {
    return husarion_ugv_diagnostics::SystemMonitorNode::GetCPUMeanUsage(usages);
  }

  float GetCPUTemperature() const
  {
    return husarion_ugv_diagnostics::SystemMonitorNode::GetCPUTemperature();
  }

  float GetRAMUsage() const { return husarion_ugv_diagnostics::SystemMonitorNode::GetRAMUsage(); }

  float GetDiskUsage() const { return husarion_ugv_diagnostics::SystemMonitorNode::GetDiskUsage(); }

  husarion_ugv_msgs::msg::SystemStatus SystemStatusToMessage(
    const husarion_ugv_diagnostics::SystemStatus & status)

  {
    return husarion_ugv_diagnostics::SystemMonitorNode::SystemStatusToMessage(status);
  }

  diagnostic_msgs::msg::DiagnosticStatus DiagnoseSystemStatus(
    const husarion_ugv_diagnostics::SystemStatus & system_status) const
  {
    diagnostic_updater::DiagnosticStatusWrapper status;
    husarion_ugv_diagnostics::SystemMonitorNode::DiagnoseSystemStatus(system_status, status);
    return status;
  }
};

class TestSystemMonitorNode : public testing::Test
{
public:
  TestSystemMonitorNode();

protected:
  std::shared_ptr<MockFilesystem> filesystem_;
  std::unique_ptr<SystemMonitorNodeWrapper> system_monitor_;
};

TestSystemMonitorNode::TestSystemMonitorNode()
{
  filesystem_ = std::make_shared<testing::NiceMock<MockFilesystem>>();
  system_monitor_ = std::make_unique<SystemMonitorNodeWrapper>(filesystem_);
}

TEST_F(TestSystemMonitorNode, GetCPUMeanUsageCorrectInput)
{
  const std::vector<float> test_usages = {100.0, 0.0, 45.0, 55.0};
  const auto expected_mean_usage = 50.0;

  const auto mean_usage = system_monitor_->GetCPUMeanUsage(test_usages);
  EXPECT_FLOAT_EQ(expected_mean_usage, mean_usage);
}

TEST_F(TestSystemMonitorNode, GetCPUMeanUsageEmptyInput)
{
  const std::vector<float> test_usages = {};

  const auto mean_usage = system_monitor_->GetCPUMeanUsage(test_usages);

  EXPECT_TRUE(std::isnan(mean_usage));
}

TEST_F(TestSystemMonitorNode, GetCPUMeanUsageOverloaded)
{
  const std::vector<float> test_usages = {150.0, 50.0, 50.0, 50.0};

  EXPECT_FLOAT_EQ(62.5, system_monitor_->GetCPUMeanUsage(test_usages));
}

TEST_F(TestSystemMonitorNode, GetCPUMeanUsageUnderloaded)
{
  const std::vector<float> test_usages = {-50.0, 50.0, 50.0, 50.0};

  EXPECT_FLOAT_EQ(37.5, system_monitor_->GetCPUMeanUsage(test_usages));
}

std::string MakeProcStat(
  const std::uint64_t cpu0_busy, const std::uint64_t cpu0_idle, const std::uint64_t cpu1_busy,
  const std::uint64_t cpu1_idle)
{
  const auto core_line = [](const std::string & name, std::uint64_t busy, std::uint64_t idle) {
    return name + " " + std::to_string(busy) + " 0 0 " + std::to_string(idle) + " 0 0 0 0 0 0\n";
  };
  return core_line("cpu", cpu0_busy + cpu1_busy, cpu0_idle + cpu1_idle) +
         core_line("cpu0", cpu0_busy, cpu0_idle) + core_line("cpu1", cpu1_busy, cpu1_idle) +
         "intr 123 0 0\nctxt 456\nbtime 1700000000\nprocesses 789\n";
}

TEST(TestProcStat, ParseProcStat)
{
  const std::string proc_stat =
    "cpu  2255 34 2290 22625563 6290 127 456 0 0 0\n"
    "cpu0 1132 34 1441 11311718 3675 127 438 10 7 3\n"
    "cpu1 1123 0 849 11313845 2614 0 18 0 0 0\n"
    "intr 114930548 113199788 3 0 5 263 0 4 [... lots more numbers ...]\n"
    "ctxt 1990473\n"
    "btime 1062191376\n"
    "processes 2915\n"
    "procs_running 1\n"
    "procs_blocked 0\n"
    "softirq 183433 0 21755 12 39 1137 231 21459 2263\n";

  const auto cores = husarion_ugv_diagnostics::ParseProcStat(proc_stat);

  ASSERT_EQ(2u, cores.size());
  EXPECT_EQ(11311718u, cores[0].idle);
  // guest and guest_nice are part of user and nice already.
  EXPECT_EQ(1132u + 34u + 1441u + 11311718u + 3675u + 127u + 438u + 10u, cores[0].total);
  EXPECT_EQ(11313845u, cores[1].idle);
  EXPECT_EQ(1123u + 849u + 11313845u + 2614u + 18u, cores[1].total);
}

TEST(TestProcStat, ParseProcStatEmpty)
{
  EXPECT_TRUE(husarion_ugv_diagnostics::ParseProcStat("").empty());
}

TEST(TestProcStat, ComputeCoreUsage)
{
  const auto usage = husarion_ugv_diagnostics::ComputeCoreUsage({100, 200}, {175, 300});

  ASSERT_TRUE(usage.has_value());
  EXPECT_FLOAT_EQ(25.0, *usage);
}

TEST(TestProcStat, ComputeCoreUsageEqualSamples)
{
  EXPECT_FALSE(husarion_ugv_diagnostics::ComputeCoreUsage({100, 200}, {100, 200}).has_value());
}

TEST(TestProcStat, ComputeCoreUsageTotalWentBackwards)
{
  EXPECT_FALSE(husarion_ugv_diagnostics::ComputeCoreUsage({100, 200}, {100, 150}).has_value());
}

TEST(TestProcStat, ComputeCoreUsageIdleWentBackwards)
{
  const auto usage = husarion_ugv_diagnostics::ComputeCoreUsage({100, 200}, {90, 300});

  ASSERT_TRUE(usage.has_value());
  EXPECT_FLOAT_EQ(100.0, *usage);
}

TEST(TestProcStat, ComputeCoreUsageIdleDeltaAboveTotalDelta)
{
  const auto usage = husarion_ugv_diagnostics::ComputeCoreUsage({100, 200}, {400, 300});

  ASSERT_TRUE(usage.has_value());
  EXPECT_FLOAT_EQ(0.0, *usage);
}

TEST(TestProcStat, ComputeCoreUsageNearUint64Max)
{
  constexpr auto kMax = std::numeric_limits<std::uint64_t>::max();
  const auto usage = husarion_ugv_diagnostics::ComputeCoreUsage(
    {kMax - 100, kMax - 50}, {kMax - 60, kMax});

  ASSERT_TRUE(usage.has_value());
  EXPECT_FLOAT_EQ(20.0, *usage);
}

TEST_F(TestSystemMonitorNode, GetCoresUsagesDeltaBetweenSamples)
{
  EXPECT_CALL(*filesystem_, ReadFile("/proc/stat"))
    .WillOnce(testing::Return(MakeProcStat(1000, 1000, 0, 2000)))
    .WillOnce(testing::Return(MakeProcStat(1075, 1025, 100, 2000)))
    .WillOnce(testing::Return(MakeProcStat(1075, 1025, 100, 2000)));

  // The node constructor already took a sample from the mock default (empty file).
  const auto since_boot = system_monitor_->GetCoresUsages();
  ASSERT_EQ(2u, since_boot.size());
  EXPECT_FLOAT_EQ(50.0, since_boot[0]);
  EXPECT_FLOAT_EQ(0.0, since_boot[1]);

  const auto delta = system_monitor_->GetCoresUsages();
  ASSERT_EQ(2u, delta.size());
  EXPECT_FLOAT_EQ(75.0, delta[0]);
  EXPECT_FLOAT_EQ(100.0, delta[1]);

  // No time elapsed: the last usage is kept.
  const auto equal = system_monitor_->GetCoresUsages();
  EXPECT_EQ(delta, equal);
}

TEST_F(TestSystemMonitorNode, GetCoresUsagesCounterWentBackwards)
{
  EXPECT_CALL(*filesystem_, ReadFile("/proc/stat"))
    .WillOnce(testing::Return(MakeProcStat(1000, 1000, 1000, 1000)))
    .WillOnce(testing::Return(MakeProcStat(500, 1000, 1100, 1100)))
    .WillOnce(testing::Return(MakeProcStat(600, 1100, 1200, 1100)));

  system_monitor_->GetCoresUsages();

  const auto backwards = system_monitor_->GetCoresUsages();
  ASSERT_EQ(2u, backwards.size());
  EXPECT_FLOAT_EQ(50.0, backwards[0]);
  EXPECT_FLOAT_EQ(50.0, backwards[1]);

  // The next delta is taken from the sample that went backwards.
  const auto recovered = system_monitor_->GetCoresUsages();
  EXPECT_FLOAT_EQ(50.0, recovered[0]);
  EXPECT_FLOAT_EQ(100.0, recovered[1]);
}

TEST_F(TestSystemMonitorNode, GetCoresUsagesReadFailure)
{
  EXPECT_CALL(*filesystem_, ReadFile("/proc/stat"))
    .WillOnce(testing::Throw(std::runtime_error("Failed to open")));

  const auto usages = system_monitor_->GetCoresUsages();

  EXPECT_TRUE(usages.empty());
  EXPECT_TRUE(std::isnan(system_monitor_->GetCPUMeanUsage(usages)));
}

TEST_F(TestSystemMonitorNode, GetCoresUsagesCoreCountChanged)
{
  EXPECT_CALL(*filesystem_, ReadFile("/proc/stat"))
    .WillOnce(testing::Return(MakeProcStat(1000, 1000, 1000, 1000)))
    .WillOnce(testing::Return("cpu0 3000 0 0 1000 0 0 0 0 0 0\n"));

  system_monitor_->GetCoresUsages();
  const auto usages = system_monitor_->GetCoresUsages();

  ASSERT_EQ(1u, usages.size());
  EXPECT_FLOAT_EQ(75.0, usages[0]);
}

TEST_F(TestSystemMonitorNode, GetCPUTemperatureValidFile)
{
  ON_CALL(*filesystem_, ReadFile(testing::_)).WillByDefault(testing::Return("25000"));

  const auto temperature = system_monitor_->GetCPUTemperature();

  EXPECT_EQ(25.0, temperature);
}

TEST_F(TestSystemMonitorNode, GetCPUTemperatureMissingFile)
{
  ON_CALL(*filesystem_, ReadFile(testing::_))
    .WillByDefault(testing::Throw(std::invalid_argument("File not found")));

  const auto temperature = system_monitor_->GetCPUTemperature();

  EXPECT_TRUE(std::isnan(temperature));
}

TEST_F(TestSystemMonitorNode, GetDiskUsageValidFilesystem)
{
  ON_CALL(*filesystem_, GetSpaceCapacity(testing::_)).WillByDefault(testing::Return(100000));
  ON_CALL(*filesystem_, GetSpaceAvailable(testing::_)).WillByDefault(testing::Return(50000));

  const auto disk_usage = system_monitor_->GetDiskUsage();

  EXPECT_EQ(50.0, disk_usage);
}

TEST_F(TestSystemMonitorNode, GetDiskUsageInvalidFilesystem)
{
  ON_CALL(*filesystem_, GetSpaceCapacity(testing::_)).WillByDefault(testing::Return(100000));
  ON_CALL(*filesystem_, GetSpaceAvailable(testing::_))
    .WillByDefault(testing::Throw(std::invalid_argument{"Filesystem not found"}));

  const auto disk_usage = system_monitor_->GetDiskUsage();

  EXPECT_TRUE(std::isnan(disk_usage));
}

TEST_F(TestSystemMonitorNode, SystemStatusToMessage)
{
  husarion_ugv_diagnostics::SystemStatus test_status;
  test_status.core_usages = {50.0, 50.0, 50.0};
  test_status.cpu_mean_usage = 50.0;
  test_status.cpu_temperature = 36.6;
  test_status.ram_usage = 30.0;
  test_status.disk_usage = 60.0;

  const auto message = system_monitor_->SystemStatusToMessage(test_status);

  EXPECT_EQ(test_status.core_usages, message.cpu_percent);
  EXPECT_FLOAT_EQ(test_status.cpu_mean_usage, message.avg_load_percent);
  EXPECT_FLOAT_EQ(test_status.cpu_temperature, message.cpu_temp);
  EXPECT_FLOAT_EQ(test_status.ram_usage, message.ram_usage_percent);
  EXPECT_FLOAT_EQ(test_status.disk_usage, message.disc_usage_percent);
}

husarion_ugv_diagnostics::SystemStatus MakeNominalSystemStatus()
{
  husarion_ugv_diagnostics::SystemStatus status;
  status.core_usages = {10.0, 20.0, 30.0, 40.0};
  status.cpu_mean_usage = 25.0;
  status.cpu_temperature = 50.0;
  status.ram_usage = 50.0;
  status.disk_usage = 50.0;
  return status;
}

TEST_F(TestSystemMonitorNode, DiagnoseSystemStatusNominal)
{
  const auto status = system_monitor_->DiagnoseSystemStatus(MakeNominalSystemStatus());
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);
}

TEST_F(TestSystemMonitorNode, DiagnoseSystemStatusPerCoreUsage)
{
  auto system_status = MakeNominalSystemStatus();
  system_status.core_usages[3] = 100.0;

  const auto status = system_monitor_->DiagnoseSystemStatus(system_status);
  // A single busy core does not change the level.
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::OK, status.level);

  std::string core_3_usage;
  for (const auto & kv : status.values) {
    if (kv.key == "CPU core 3 usage (%)") {
      core_3_usage = kv.value;
    }
  }
  EXPECT_FLOAT_EQ(100.0, std::stof(core_3_usage));
}

TEST_F(TestSystemMonitorNode, DiagnoseSystemStatusDiskFull)
{
  // RAM and disk share the same 90 % default threshold.
  auto system_status = MakeNominalSystemStatus();
  system_status.disk_usage = 95.0;

  const auto status = system_monitor_->DiagnoseSystemStatus(system_status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
}

TEST_F(TestSystemMonitorNode, DiagnoseSystemStatusRAMFull)
{
  auto system_status = MakeNominalSystemStatus();
  system_status.ram_usage = 95.0;

  const auto status = system_monitor_->DiagnoseSystemStatus(system_status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::WARN, status.level);
}

TEST_F(TestSystemMonitorNode, DiagnoseSystemStatusDiskUnknown)
{
  auto system_status = MakeNominalSystemStatus();
  system_status.disk_usage = std::numeric_limits<float>::quiet_NaN();

  const auto status = system_monitor_->DiagnoseSystemStatus(system_status);
  EXPECT_EQ(diagnostic_updater::DiagnosticStatusWrapper::ERROR, status.level);
}

TEST(TestSystemMonitorNodeSpin, ProcStatReadOncePerPublishedStatus)
{
  auto filesystem = std::make_shared<testing::NiceMock<MockFilesystem>>();
  std::atomic<int> proc_stat_reads = 0;
  ON_CALL(*filesystem, ReadFile("/proc/stat"))
    .WillByDefault([&proc_stat_reads](const std::string &) {
      ++proc_stat_reads;
      return MakeProcStat(1000, 1000, 1000, 1000);
    });

  auto system_monitor = std::make_shared<SystemMonitorNodeWrapper>(filesystem);
  auto test_node = std::make_shared<rclcpp::Node>("test_system_monitor_listener");
  int status_count = 0;
  int reads_at_first_status = 0;
  int diagnostics_count = 0;
  auto status_sub = test_node->create_subscription<husarion_ugv_msgs::msg::SystemStatus>(
    "system_status", 10,
    [&status_count, &reads_at_first_status,
     &proc_stat_reads](husarion_ugv_msgs::msg::SystemStatus::SharedPtr) {
      if (status_count++ == 0) {
        reads_at_first_status = proc_stat_reads.load();
      }
    });
  auto diagnostics_sub = test_node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "diagnostics", 10, [&diagnostics_count](diagnostic_msgs::msg::DiagnosticArray::SharedPtr) {
      ++diagnostics_count;
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(system_monitor);
  executor.add_node(test_node);
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
  while (std::chrono::steady_clock::now() < end) {
    executor.spin_some(std::chrono::milliseconds(10));
  }

  ASSERT_GT(diagnostics_count, 0);
  ASSERT_GT(status_count, 1);
  // Counted from the first delivered status: statuses published before the subscription matched
  // are lost under volatile QoS. One read per timer tick, the diagnostic task reuses the last
  // status, and one status may still be in flight when spinning stops.
  const int reads_since_first_status = proc_stat_reads.load() - reads_at_first_status;
  EXPECT_GE(reads_since_first_status, status_count - 1);
  EXPECT_LE(reads_since_first_status, status_count);
}

TEST(TestSystemMonitorNodeTiming, GetSystemStatusDoesNotBlock)
{
  auto system_monitor = std::make_unique<SystemMonitorNodeWrapper>(
    std::make_shared<husarion_ugv_diagnostics::Filesystem>());

  constexpr int kIterations = 20;
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < kIterations; ++i) {
    system_monitor->GetSystemStatus();
  }
  const auto mean_duration = (std::chrono::steady_clock::now() - start) / kIterations;
  const auto mean_duration_us =
    std::chrono::duration_cast<std::chrono::microseconds>(mean_duration).count();
  std::cout << "GetSystemStatus mean duration: " << mean_duration_us << " us" << std::endl;

  EXPECT_LT(mean_duration, std::chrono::milliseconds(50));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(0, nullptr);

  auto result = RUN_ALL_TESTS();

  rclcpp::shutdown();
  return result;
}
