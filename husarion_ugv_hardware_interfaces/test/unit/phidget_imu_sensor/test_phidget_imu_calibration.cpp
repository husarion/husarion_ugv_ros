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

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <utility>

#include <gtest/gtest.h>

#include "phidgets_api/spatial.hpp"

#include "husarion_ugv_hardware_interfaces/phidget_imu_sensor/phidget_imu_sensor.hpp"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using std::chrono::milliseconds;
using std::chrono::steady_clock;

namespace
{

struct FakeBoard
{
  std::atomic_bool sends_data{true};
  std::atomic_int zero_calls{0};
  // Rate the gyroscope reports at rest, before and after zeroing [deg/s]
  std::atomic<double> rate_before{0.0};
  std::atomic<double> rate_after{0.0};
  std::atomic_bool stop{false};
  std::thread thread;
};

FakeBoard * board = nullptr;

}  // namespace

// Replaces the phidgets_api implementation, so the sensor runs without a board.
namespace phidgets
{

Spatial::Spatial(
  int32_t, int, bool,
  std::function<void(const double[3], const double[3], const double[3], double)> data_handler,
  std::function<void(const double[4], double)>, std::function<void()>, std::function<void()>)
: serial_number_(0), data_handler_(std::move(data_handler))
{
  board->thread = std::thread([this]() {
    const double acceleration[3] = {0.0, 0.0, 1.0};
    const double magnetic_field[3] = {0.1, 0.1, 0.1};
    double noise = 0.02;
    for (double time = 0.0; !board->stop; time += 8.0) {
      std::this_thread::sleep_for(milliseconds(8));
      noise = -noise;
      const double rate = (board->zero_calls ? board->rate_after : board->rate_before) + noise;
      const double angular_rate[3] = {rate, rate, rate};
      if (board->sends_data) {
        data_handler_(acceleration, angular_rate, magnetic_field, time);
      }
    }
  });
}

Spatial::~Spatial()
{
  board->stop = true;
  board->thread.join();
}

int32_t Spatial::getSerialNumber() const noexcept { return serial_number_; }
void Spatial::zero() const { board->zero_calls++; }
void Spatial::setDataInterval(uint32_t) const {}
void Spatial::setHeatingEnabled(bool) {}
void Spatial::setCompassCorrectionParameters(
  double, double, double, double, double, double, double, double, double, double, double, double,
  double)
{
}

}  // namespace phidgets

class PhidgetImuSensorWrapper : public husarion_ugv_hardware_interfaces::PhidgetImuSensor
{
public:
  PhidgetImuSensorWrapper()
  {
    params_.serial = -1;
    params_.hub_port = 0;
    params_.data_interval_ms = 8;
    params_.use_madgwick_filter = false;
    params_.remove_gravity_vector = false;
    imu_sensor_state_.resize(kImuInterfacesSize, std::nan(""));
  }

  using PhidgetImuSensor::SpatialAttachCallback;
  using PhidgetImuSensor::SpatialDetachCallback;

  CallbackReturn Activate() { return on_activate(rclcpp_lifecycle::State{}); }
  double GetRate() const { return imu_sensor_state_[angular_velocity_z]; }
};

class TestPhidgetImuCalibration : public testing::Test
{
protected:
  TestPhidgetImuCalibration() { board = &board_; }

  milliseconds Activate()
  {
    const auto start = steady_clock::now();
    EXPECT_EQ(sensor_->Activate(), CallbackReturn::SUCCESS);
    return std::chrono::duration_cast<milliseconds>(steady_clock::now() - start);
  }

  FakeBoard board_;
  std::unique_ptr<PhidgetImuSensorWrapper> sensor_ = std::make_unique<PhidgetImuSensorWrapper>();
};

TEST_F(TestPhidgetImuCalibration, ActivationWaitsForZeroingAndReconnectionDoesNotRepeatIt)
{
  board_.rate_before = 5.0;

  EXPECT_GE(Activate(), milliseconds(3500));
  EXPECT_EQ(board_.zero_calls, 1);
  std::this_thread::sleep_for(milliseconds(50));
  EXPECT_NEAR(sensor_->GetRate(), 0.0, 0.001);

  sensor_->SpatialDetachCallback();
  const auto start = steady_clock::now();
  sensor_->SpatialAttachCallback();
  EXPECT_LT(steady_clock::now() - start, milliseconds(500));
  EXPECT_EQ(board_.zero_calls, 1);
  std::this_thread::sleep_for(milliseconds(50));
  EXPECT_TRUE(std::isfinite(sensor_->GetRate()));
}

TEST_F(TestPhidgetImuCalibration, OffsetThatStaysDoesNotBlockTheDriver)
{
  board_.rate_after = 5.0;

  Activate();
  EXPECT_EQ(board_.zero_calls, husarion_ugv_hardware_interfaces::GyroZeroing::kMaxAttempts);
  std::this_thread::sleep_for(milliseconds(50));
  EXPECT_TRUE(std::isfinite(sensor_->GetRate()));
}

TEST_F(TestPhidgetImuCalibration, MissingDataDoesNotBlockTheDriver)
{
  board_.sends_data = false;

  EXPECT_LT(Activate(), PhidgetImuSensorWrapper::kCalibrationTimeout + milliseconds(1000));
  EXPECT_EQ(board_.zero_calls, 0);
}
