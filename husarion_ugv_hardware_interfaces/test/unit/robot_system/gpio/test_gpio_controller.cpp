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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <functional>
#include <future>
#include <mutex>
#include <set>
#include <thread>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <gpiod.hpp>

#include <husarion_ugv_hardware_interfaces/robot_system/gpio/gpio_controller.hpp>

using GPIOInfo = husarion_ugv_hardware_interfaces::GPIOInfo;
using GPIOPin = husarion_ugv_hardware_interfaces::GPIOPin;

class MockGPIODriver : public husarion_ugv_hardware_interfaces::GPIODriverInterface
{
public:
  MOCK_METHOD(
    void, GPIOMonitorEnable,
    (const bool use_rt, const unsigned gpio_monit_thread_sched_priority,
     const int gpio_monit_thread_cpu),
    (override));
  MOCK_METHOD(void, GPIOMonitorDisable, (), (override));
  MOCK_METHOD(
    void, ConfigureEdgeEventCallback, (const std::function<void(const GPIOInfo &)> & callback),
    (override));
  MOCK_METHOD(
    void, ChangePinDirection, (const GPIOPin pin, const gpiod::line::direction direction),
    (override));
  MOCK_METHOD(bool, IsPinAvailable, (const GPIOPin pin), (const, override));
  MOCK_METHOD(bool, IsPinActive, (const GPIOPin pin), (override));
  MOCK_METHOD(
    bool, SetPinValue,
    (const GPIOPin pin, const bool value,
     const std::chrono::milliseconds & pin_validation_wait_time),
    (override));

  using NiceMock = testing::NiceMock<MockGPIODriver>;
};

class GPIOControllerWrapper : public husarion_ugv_hardware_interfaces::GPIOController
{
public:
  GPIOControllerWrapper(std::shared_ptr<MockGPIODriver> gpio_driver)
  : husarion_ugv_hardware_interfaces::GPIOController(gpio_driver)
  {
  }

  void WatchdogEnable() { this->watchdog_->TurnOn(); }
  void WatchdogDisable() { this->watchdog_->TurnOff(); }
  bool IsWatchdogEnabled() { return this->watchdog_->IsWatchdogEnabled(); }
};

class TestGPIOController : public ::testing::Test
{
public:
  TestGPIOController();
  ~TestGPIOController() { gpio_controller_wrapper_.reset(); }

protected:
  float GetRobotVersion();

  std::shared_ptr<MockGPIODriver::NiceMock> gpio_driver_;
  std::unique_ptr<GPIOControllerWrapper> gpio_controller_wrapper_;
  static constexpr int watchdog_edges_per_100ms_ = 10;
};

TestGPIOController::TestGPIOController()
{
  gpio_driver_ = std::make_shared<MockGPIODriver::NiceMock>();

  // Mock methods called during the initialization process
  ON_CALL(*gpio_driver_, SetPinValue(GPIOPin::VMOT_ON, true, testing::_))
    .WillByDefault(testing::Return(true));
  ON_CALL(*gpio_driver_, SetPinValue(GPIOPin::DRIVER_EN, true, testing::_))
    .WillByDefault(testing::Return(true));
  ON_CALL(*gpio_driver_, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(true));
  // The watchdog thread reads its pin as soon as a test turns it on, also while that test expects
  // IsPinActive() for another pin, so reads are always allowed. A test's own expectations, set
  // later, take precedence.
  EXPECT_CALL(*gpio_driver_, IsPinActive(testing::_)).Times(testing::AnyNumber());

  gpio_controller_wrapper_ = std::make_unique<GPIOControllerWrapper>(gpio_driver_);
  gpio_controller_wrapper_->Start();
}

struct GPIOTestParam
{
  GPIOPin pin;
  std::function<bool(GPIOControllerWrapper *, bool)> enable_method;
  bool is_inverted = false;
};

class ParametrizedTestGPIOController : public TestGPIOController,
                                       public ::testing::WithParamInterface<GPIOTestParam>
{
};

TEST(TestGPIOControllerInitialization, GPIODriverUninitialized)
{
  std::shared_ptr<MockGPIODriver> gpio_driver;

  EXPECT_THROW(std::make_unique<GPIOControllerWrapper>(gpio_driver), std::runtime_error);
}

TEST(TestGPIOControllerInitialization, WatchdogPinNotAvailable)
{
  auto gpio_driver = std::make_shared<MockGPIODriver>();

  EXPECT_CALL(*gpio_driver, SetPinValue(testing::_, true, testing::_))
    .Times(2)
    .WillRepeatedly(testing::Return(true));
  ON_CALL(*gpio_driver, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(false));

  auto gpio_controller_wrapper = std::make_unique<GPIOControllerWrapper>(gpio_driver);

  EXPECT_THROW(gpio_controller_wrapper->Start(), std::runtime_error);
}

TEST_F(TestGPIOController, TestMotorsInitSuccess)
{
  ON_CALL(*gpio_driver_, IsPinActive(GPIOPin::VMOT_ON)).WillByDefault(testing::Return(true));
  ON_CALL(*gpio_driver_, IsPinActive(GPIOPin::DRIVER_EN)).WillByDefault(testing::Return(true));

  EXPECT_TRUE(gpio_controller_wrapper_->IsPinActive(GPIOPin::VMOT_ON));
  EXPECT_TRUE(gpio_controller_wrapper_->IsPinActive(GPIOPin::DRIVER_EN));
}

TEST_F(TestGPIOController, TestEStopResetAlreadyDeactivated)
{
  // The E_STOP_RESET pin is already deactivated
  EXPECT_CALL(*gpio_driver_, IsPinActive(GPIOPin::E_STOP_RESET)).WillOnce(testing::Return(true));

  gpio_controller_wrapper_->EStopReset();
}

TEST_F(TestGPIOController, EStopResetInterruptedBeforeItWaits)
{
  ON_CALL(*gpio_driver_, IsPinActive(GPIOPin::E_STOP_RESET)).WillByDefault(testing::Return(false));

  gpio_controller_wrapper_->ClearEStopResetInterrupt();
  gpio_controller_wrapper_->InterruptEStopReset();

  const auto start = std::chrono::steady_clock::now();
  EXPECT_THROW(
    gpio_controller_wrapper_->EStopReset(),
    husarion_ugv_hardware_interfaces::EStopResetInterrupted);
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(50));
}

TEST_F(TestGPIOController, EStopResetInterruptedBetweenItsWaits)
{
  ON_CALL(*gpio_driver_, IsPinActive(GPIOPin::E_STOP_RESET)).WillByDefault(testing::Return(false));
  // The pin goes back to an input between the two waits of the reset.
  ON_CALL(*gpio_driver_, ChangePinDirection(GPIOPin::E_STOP_RESET, gpiod::line::direction::INPUT))
    .WillByDefault(testing::Invoke([this](GPIOPin, gpiod::line::direction) {
      gpio_controller_wrapper_->InterruptEStopReset();
    }));

  gpio_controller_wrapper_->ClearEStopResetInterrupt();

  const auto start = std::chrono::steady_clock::now();
  EXPECT_THROW(
    gpio_controller_wrapper_->EStopReset(),
    husarion_ugv_hardware_interfaces::EStopResetInterrupted);
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(150));
}

TEST_F(TestGPIOController, ClearEStopResetInterruptDropsAnEarlierInterrupt)
{
  // Latched when the reset starts, released when it checks the line at the end.
  EXPECT_CALL(*gpio_driver_, IsPinActive(GPIOPin::E_STOP_RESET))
    .WillOnce(testing::Return(false))
    .WillOnce(testing::Return(true));

  gpio_controller_wrapper_->InterruptEStopReset();
  gpio_controller_wrapper_->ClearEStopResetInterrupt();

  EXPECT_NO_THROW(gpio_controller_wrapper_->EStopReset());
  EXPECT_TRUE(gpio_controller_wrapper_->IsWatchdogEnabled());
}

TEST_P(ParametrizedTestGPIOController, TestGPIOEnableDisable)
{
  const auto & param = GetParam();

  // Set the enable command based on the pin inversion
  auto const enable = param.is_inverted ? false : true;
  auto const disable = !enable;

  // Enable GPIO
  EXPECT_CALL(*gpio_driver_, SetPinValue(param.pin, enable, testing::_))
    .WillOnce(testing::Return(true));
  EXPECT_CALL(*gpio_driver_, IsPinActive(param.pin)).WillOnce(testing::Return(enable));

  param.enable_method(gpio_controller_wrapper_.get(), true);
  EXPECT_EQ(enable, gpio_controller_wrapper_->IsPinActive(param.pin));

  // Disable GPIO
  EXPECT_CALL(*gpio_driver_, SetPinValue(param.pin, disable, testing::_))
    .WillOnce(testing::Return(true));
  EXPECT_CALL(*gpio_driver_, IsPinActive(param.pin)).WillOnce(testing::Return(disable));

  param.enable_method(gpio_controller_wrapper_.get(), false);
  EXPECT_EQ(disable, gpio_controller_wrapper_->IsPinActive(param.pin));
}

INSTANTIATE_TEST_SUITE_P(
  GPIOTests, ParametrizedTestGPIOController,
  ::testing::Values(
    GPIOTestParam{GPIOPin::DRIVER_EN, &GPIOControllerWrapper::MotorPowerEnable},
    GPIOTestParam{GPIOPin::AUX_PW_EN, &GPIOControllerWrapper::AUXPowerEnable},
    GPIOTestParam{GPIOPin::FAN_SW, &GPIOControllerWrapper::FanEnable},
    GPIOTestParam{GPIOPin::VDIG_OFF, &GPIOControllerWrapper::DigitalPowerEnable, true},
    GPIOTestParam{GPIOPin::CHRG_DISABLE, &GPIOControllerWrapper::ChargerEnable, true},
    GPIOTestParam{GPIOPin::LED_SBC_SEL, &GPIOControllerWrapper::LEDControlEnable}));

TEST_F(TestGPIOController, StopTurnsOffWatchdogAndMonitor)
{
  gpio_controller_wrapper_->WatchdogEnable();
  ASSERT_TRUE(gpio_controller_wrapper_->IsWatchdogEnabled());

  // The watchdog reads pins through the monitor, so it must be off before the monitor stops.
  EXPECT_CALL(*gpio_driver_, GPIOMonitorDisable()).WillOnce(testing::Invoke([&]() {
    EXPECT_FALSE(gpio_controller_wrapper_->IsWatchdogEnabled());
  }));
  gpio_controller_wrapper_->Stop();

  EXPECT_FALSE(gpio_controller_wrapper_->IsWatchdogEnabled());

  // For the rest of the teardown, a reset still in flight cannot release the e-stop.
  ON_CALL(*gpio_driver_, IsPinActive(GPIOPin::E_STOP_RESET)).WillByDefault(testing::Return(false));
  EXPECT_CALL(*gpio_driver_, SetPinValue(GPIOPin::E_STOP_RESET, testing::_, testing::_)).Times(0);
  EXPECT_THROW(gpio_controller_wrapper_->EStopReset(), std::runtime_error);
  EXPECT_FALSE(gpio_controller_wrapper_->IsWatchdogEnabled());
}

TEST(TestGPIOControllerInitialization, StartForwardsThreadSettings)
{
  auto gpio_driver = std::make_shared<MockGPIODriver::NiceMock>();
  ON_CALL(*gpio_driver, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(true));
  ON_CALL(*gpio_driver, SetPinValue(testing::_, testing::_, testing::_))
    .WillByDefault(testing::Return(true));

  EXPECT_CALL(*gpio_driver, GPIOMonitorEnable(true, 55u, 2)).Times(1);
  husarion_ugv_hardware_interfaces::GPIOController gpio_controller(gpio_driver, 70, 55, 1, 2);
  gpio_controller.Start();
}

TEST_F(TestGPIOController, TestQueryControlInterfaceIOStates)
{
  EXPECT_CALL(*gpio_driver_, IsPinActive(testing::_))
    .Times(7)
    .WillRepeatedly(testing::Return(true));

  std::unordered_map<GPIOPin, bool> io_states =
    gpio_controller_wrapper_->QueryControlInterfaceIOStates();

  ASSERT_EQ(io_states.size(), 7);

  for (const auto & [pin, state] : io_states) {
    EXPECT_TRUE(state);
  }
}

// Records every write to the watchdog pin: how many, the last value and which threads wrote.
class WatchdogPinRecorder
{
public:
  explicit WatchdogPinRecorder(MockGPIODriver & gpio_driver)
  {
    ON_CALL(gpio_driver, SetPinValue(GPIOPin::WATCHDOG, testing::_, testing::_))
      .WillByDefault([this](const GPIOPin, const bool value, const std::chrono::milliseconds &) {
        std::lock_guard<std::mutex> lck(mtx_);
        ++writes_;
        last_value_ = value;
        writer_threads_.insert(std::this_thread::get_id());
        return true;
      });
  }

  int Writes()
  {
    std::lock_guard<std::mutex> lck(mtx_);
    return writes_;
  }

  bool LastValue()
  {
    std::lock_guard<std::mutex> lck(mtx_);
    return last_value_;
  }

  std::set<std::thread::id> WriterThreads()
  {
    std::lock_guard<std::mutex> lck(mtx_);
    return writer_threads_;
  }

private:
  std::mutex mtx_;
  int writes_ = 0;
  bool last_value_ = false;
  std::set<std::thread::id> writer_threads_;
};

TEST_F(TestGPIOController, WatchdogKeepsOneThreadAcrossTurnOnTurnOff)
{
  WatchdogPinRecorder recorder(*gpio_driver_);

  for (int cycle = 0; cycle < 3; ++cycle) {
    const int writes_before = recorder.Writes();
    gpio_controller_wrapper_->WatchdogEnable();
    EXPECT_TRUE(gpio_controller_wrapper_->IsWatchdogEnabled());

    // Checks that the heartbeat toggles, not its rate: a slow CI host may start the thread late.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (recorder.Writes() - writes_before < watchdog_edges_per_100ms_ / 2 &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_GE(recorder.Writes() - writes_before, watchdog_edges_per_100ms_ / 2);

    gpio_controller_wrapper_->WatchdogDisable();
    EXPECT_FALSE(gpio_controller_wrapper_->IsWatchdogEnabled());

    // Off means stopped and low by the time TurnOff returns, not some time later.
    const int writes_after_off = recorder.Writes();
    EXPECT_FALSE(recorder.LastValue());
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_EQ(recorder.Writes(), writes_after_off);
  }

  // Only the watchdog thread writes the pin, TurnOff waits for it.
  auto writers = recorder.WriterThreads();
  writers.erase(std::this_thread::get_id());
  EXPECT_EQ(writers.size(), 1u);
}

TEST(TestWatchdog, TurnOffWhenOffAndTurnOnWhenOn)
{
  auto gpio_driver = std::make_shared<MockGPIODriver::NiceMock>();
  ON_CALL(*gpio_driver, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(true));
  WatchdogPinRecorder recorder(*gpio_driver);

  husarion_ugv_hardware_interfaces::Watchdog watchdog(gpio_driver);
  EXPECT_FALSE(watchdog.IsWatchdogEnabled());
  EXPECT_TRUE(watchdog.TurnOff());
  EXPECT_EQ(recorder.Writes(), 0);

  EXPECT_TRUE(watchdog.TurnOn());
  EXPECT_TRUE(watchdog.TurnOn());
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  EXPECT_TRUE(watchdog.TurnOff());
  EXPECT_FALSE(recorder.LastValue());
}

TEST(TestWatchdog, StopsWhenTheControlLoopStopsKicking)
{
  auto gpio_driver = std::make_shared<MockGPIODriver::NiceMock>();
  ON_CALL(*gpio_driver, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(true));
  WatchdogPinRecorder recorder(*gpio_driver);

  husarion_ugv_hardware_interfaces::Watchdog watchdog(
    gpio_driver, husarion_ugv_hardware_interfaces::Watchdog::kWatchdogSchedPriority, -1,
    husarion_ugv_hardware_interfaces::Watchdog::kPeriod, std::chrono::milliseconds(60));
  EXPECT_TRUE(watchdog.TurnOn());

  // Kicked like the control loop does it, the heartbeat goes on well past the timeout.
  const auto kick_until = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
  while (std::chrono::steady_clock::now() < kick_until) {
    watchdog.Kick();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_TRUE(watchdog.IsWatchdogEnabled());
  EXPECT_GT(recorder.Writes(), 10);

  testing::internal::CaptureStderr();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (watchdog.IsWatchdogEnabled() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  const auto stopped_after = std::chrono::steady_clock::now() - kick_until;
  EXPECT_FALSE(watchdog.IsWatchdogEnabled());
  EXPECT_LT(stopped_after, std::chrono::milliseconds(300));

  // TurnOff() returns once the heartbeat has driven the pin low.
  EXPECT_TRUE(watchdog.TurnOff());
  EXPECT_FALSE(recorder.LastValue());
  EXPECT_NE(
    testing::internal::GetCapturedStderr().find("the control loop did not run"), std::string::npos);

  // A reset turns it on again with a full timeout, however old the last kick is.
  const int writes = recorder.Writes();
  EXPECT_TRUE(watchdog.TurnOn());
  std::this_thread::sleep_for(std::chrono::milliseconds(35));
  EXPECT_TRUE(watchdog.IsWatchdogEnabled());
  EXPECT_GT(recorder.Writes(), writes);
}

TEST(TestWatchdog, WithoutALivenessTimeoutKicksAreNotNeeded)
{
  auto gpio_driver = std::make_shared<MockGPIODriver::NiceMock>();
  ON_CALL(*gpio_driver, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(true));

  husarion_ugv_hardware_interfaces::Watchdog watchdog(gpio_driver);
  EXPECT_TRUE(watchdog.TurnOn());
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  EXPECT_TRUE(watchdog.IsWatchdogEnabled());
}

TEST(TestWatchdog, TurnOffDoesNotWaitOutThePeriod)
{
  auto gpio_driver = std::make_shared<MockGPIODriver::NiceMock>();
  ON_CALL(*gpio_driver, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(true));
  WatchdogPinRecorder recorder(*gpio_driver);

  // A heartbeat that slept out its period would hold TurnOff for 30 s, past the 5 s check below.
  // Waiting on the condition, it is woken at once. The period stays short enough that a regression
  // fails the test instead of hanging it.
  husarion_ugv_hardware_interfaces::Watchdog watchdog(
    gpio_driver, husarion_ugv_hardware_interfaces::Watchdog::kWatchdogSchedPriority, -1,
    std::chrono::seconds(30));
  watchdog.TurnOn();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (recorder.Writes() == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::yield();
  }
  ASSERT_EQ(recorder.Writes(), 1);

  auto turn_off = std::async(std::launch::async, [&]() { return watchdog.TurnOff(); });
  ASSERT_EQ(turn_off.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  EXPECT_TRUE(turn_off.get());
  EXPECT_FALSE(recorder.LastValue());
}

// Releases a heartbeat held in a mocked SetPinValue when a test returns early, so the watchdog
// destructor does not join a thread that waits forever. Declare it after the watchdog.
struct ReleaseOnExit
{
  std::mutex & mtx;
  std::condition_variable & cv;
  bool & release;
  ~ReleaseOnExit()
  {
    {
      std::lock_guard<std::mutex> lck(mtx);
      release = true;
    }
    cv.notify_all();
  }
};

TEST(TestWatchdog, TurnOffWaitsForTheHeartbeat)
{
  // A trigger must not return while the heartbeat can still raise the pin, so TurnOff waits for
  // a heartbeat that is held off, as the join did.
  auto gpio_driver = std::make_shared<MockGPIODriver::NiceMock>();
  ON_CALL(*gpio_driver, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(true));

  std::mutex mtx;
  std::condition_variable cv;
  bool heartbeat_blocked = false;
  bool release = false;
  bool last_value = true;
  int writes = 0;
  ON_CALL(*gpio_driver, SetPinValue(GPIOPin::WATCHDOG, testing::_, testing::_))
    .WillByDefault([&](const GPIOPin, const bool value, const std::chrono::milliseconds &) {
      std::unique_lock<std::mutex> lck(mtx);
      if (!release) {
        heartbeat_blocked = true;
        cv.notify_all();
        cv.wait(lck, [&]() { return release; });
      }
      last_value = value;
      ++writes;
      return true;
    });

  husarion_ugv_hardware_interfaces::Watchdog watchdog(gpio_driver);
  ReleaseOnExit release_on_exit{mtx, cv, release};
  watchdog.TurnOn();
  {
    std::unique_lock<std::mutex> lck(mtx);
    ASSERT_TRUE(cv.wait_for(lck, std::chrono::seconds(1), [&]() { return heartbeat_blocked; }));
  }

  auto turn_off = std::async(std::launch::async, [&]() { return watchdog.TurnOff(); });
  // Release the write only once TurnOff has cleared the enable flag, or the heartbeat would
  // finish it and keep toggling.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (watchdog.IsWatchdogEnabled() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::yield();
  }
  // Not ASSERT: an early return would destroy turn_off before ReleaseOnExit and wait forever.
  EXPECT_FALSE(watchdog.IsWatchdogEnabled());
  EXPECT_EQ(turn_off.wait_for(std::chrono::milliseconds(50)), std::future_status::timeout);
  {
    std::lock_guard<std::mutex> lck(mtx);
    release = true;
  }
  cv.notify_all();

  ASSERT_EQ(turn_off.wait_for(std::chrono::seconds(1)), std::future_status::ready);
  EXPECT_TRUE(turn_off.get());
  std::lock_guard<std::mutex> lck(mtx);
  EXPECT_FALSE(last_value);
  // The blocked toggle and the final low write, nothing after TurnOff returned.
  EXPECT_EQ(writes, 2);
}

TEST(TestWatchdog, CloseRefusesTurnOnForGood)
{
  // GPIOController::Stop() closes the watchdog without the e-stop mutex, so a reset still in
  // flight can call TurnOn while Close waits for the heartbeat. It must not start it again.
  auto gpio_driver = std::make_shared<MockGPIODriver::NiceMock>();
  ON_CALL(*gpio_driver, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(true));

  std::mutex mtx;
  std::condition_variable cv;
  bool heartbeat_blocked = false;
  bool release = false;
  bool last_value = true;
  ON_CALL(*gpio_driver, SetPinValue(GPIOPin::WATCHDOG, testing::_, testing::_))
    .WillByDefault([&](const GPIOPin, const bool value, const std::chrono::milliseconds &) {
      std::unique_lock<std::mutex> lck(mtx);
      if (!release) {
        heartbeat_blocked = true;
        cv.notify_all();
        cv.wait(lck, [&]() { return release; });
      }
      last_value = value;
      return true;
    });

  husarion_ugv_hardware_interfaces::Watchdog watchdog(gpio_driver);
  ReleaseOnExit release_on_exit{mtx, cv, release};
  watchdog.TurnOn();
  {
    std::unique_lock<std::mutex> lck(mtx);
    ASSERT_TRUE(cv.wait_for(lck, std::chrono::seconds(1), [&]() { return heartbeat_blocked; }));
  }

  auto close = std::async(std::launch::async, [&]() { watchdog.Close(); });
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (watchdog.IsWatchdogEnabled() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::yield();
  }
  EXPECT_FALSE(watchdog.TurnOn());
  EXPECT_EQ(close.wait_for(std::chrono::milliseconds(50)), std::future_status::timeout);
  {
    std::lock_guard<std::mutex> lck(mtx);
    release = true;
  }
  cv.notify_all();

  ASSERT_EQ(close.wait_for(std::chrono::seconds(1)), std::future_status::ready);
  EXPECT_FALSE(watchdog.TurnOn());
  EXPECT_FALSE(watchdog.IsWatchdogEnabled());
  std::lock_guard<std::mutex> lck(mtx);
  EXPECT_FALSE(last_value);
}

TEST(TestWatchdog, RapidTurnOffTurnOnLeavesThePinLow)
{
  auto gpio_driver = std::make_shared<MockGPIODriver::NiceMock>();
  ON_CALL(*gpio_driver, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(true));
  WatchdogPinRecorder recorder(*gpio_driver);
  husarion_ugv_hardware_interfaces::Watchdog watchdog(gpio_driver);

  for (int i = 0; i < 300; ++i) {
    EXPECT_TRUE(watchdog.TurnOn());
    EXPECT_TRUE(watchdog.TurnOff());
    EXPECT_FALSE(recorder.LastValue()) << "iteration " << i;
  }
  // Nothing writes the pin once TurnOff returned.
  const int writes = recorder.Writes();
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  EXPECT_EQ(recorder.Writes(), writes);
  auto writers = recorder.WriterThreads();
  writers.erase(std::this_thread::get_id());
  EXPECT_LE(writers.size(), 1u);
}

TEST(TestWatchdog, CloseWhileOffAndDestroy)
{
  auto gpio_driver = std::make_shared<MockGPIODriver::NiceMock>();
  ON_CALL(*gpio_driver, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(true));
  WatchdogPinRecorder recorder(*gpio_driver);
  {
    husarion_ugv_hardware_interfaces::Watchdog watchdog(gpio_driver);
    watchdog.Close();
    EXPECT_FALSE(watchdog.TurnOn());
    EXPECT_FALSE(watchdog.IsWatchdogEnabled());
  }
  EXPECT_EQ(recorder.Writes(), 0);
}

TEST(TestWatchdog, CloseWhileOnAndDestroy)
{
  auto gpio_driver = std::make_shared<MockGPIODriver::NiceMock>();
  ON_CALL(*gpio_driver, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(true));
  WatchdogPinRecorder recorder(*gpio_driver);
  {
    husarion_ugv_hardware_interfaces::Watchdog watchdog(gpio_driver);
    watchdog.TurnOn();
    watchdog.Close();
    EXPECT_FALSE(recorder.LastValue());
  }
  EXPECT_FALSE(recorder.LastValue());
}

TEST(TestWatchdog, DestructionJoinsWhileOn)
{
  auto gpio_driver = std::make_shared<MockGPIODriver::NiceMock>();
  ON_CALL(*gpio_driver, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(true));
  WatchdogPinRecorder recorder(*gpio_driver);

  {
    husarion_ugv_hardware_interfaces::Watchdog watchdog(gpio_driver);
    watchdog.TurnOn();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (recorder.Writes() == 0 && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  // The thread is gone and left the pin low.
  const int writes = recorder.Writes();
  EXPECT_GT(writes, 0);
  EXPECT_FALSE(recorder.LastValue());
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  EXPECT_EQ(recorder.Writes(), writes);
}

TEST(TestWatchdog, DestructionJoinsWhileParked)
{
  auto gpio_driver = std::make_shared<MockGPIODriver::NiceMock>();
  ON_CALL(*gpio_driver, IsPinAvailable(GPIOPin::WATCHDOG)).WillByDefault(testing::Return(true));
  WatchdogPinRecorder recorder(*gpio_driver);

  {
    husarion_ugv_hardware_interfaces::Watchdog watchdog(gpio_driver);
  }

  EXPECT_EQ(recorder.Writes(), 0);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);

  auto result = RUN_ALL_TESTS();

  return result;
}
