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

#include <chrono>
#include <filesystem>
#include <iterator>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "husarion_ugv_manager/plugins/command_handler.hpp"

using husarion_ugv_manager::CommandHandler;
using husarion_ugv_manager::CommandState;

namespace
{

CommandState WaitUntilDone(CommandHandler & handler)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (handler.GetState() == CommandState::RUNNING &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return handler.GetState();
}

std::size_t OpenFdCount()
{
  return std::distance(
    std::filesystem::directory_iterator("/proc/self/fd"), std::filesystem::directory_iterator{});
}

}  // namespace

TEST(TestCommandHandler, ArgvIsNotInterpretedByAShell)
{
  const std::string marker = testing::TempDir() + "command_handler_pwned";
  std::filesystem::remove(marker);
  const std::string arg = "a; touch " + marker + " $(touch " + marker + ")";

  CommandHandler handler;
  handler.Execute(std::vector<std::string>{"echo", arg}, std::chrono::seconds(2));

  ASSERT_EQ(CommandState::SUCCESS, WaitUntilDone(handler)) << handler.GetError();
  EXPECT_NE(std::string::npos, handler.GetOutput().find(arg));
  EXPECT_FALSE(std::filesystem::exists(marker));
}

TEST(TestCommandHandler, MissingProgramFails)
{
  CommandHandler handler;
  handler.Execute(
    std::vector<std::string>{"program_with_rather_impossible_name"}, std::chrono::seconds(2));
  EXPECT_EQ(CommandState::FAILURE, WaitUntilDone(handler));
}

TEST(TestCommandHandler, ShellCommandStillRunsInAShell)
{
  CommandHandler handler;
  handler.Execute("echo a && echo b", std::chrono::seconds(2));
  ASSERT_EQ(CommandState::SUCCESS, WaitUntilDone(handler)) << handler.GetError();
  EXPECT_NE(std::string::npos, handler.GetOutput().find("a\nb"));
}

TEST(TestCommandHandler, ExecuteAgainAfterACommandFinished)
{
  CommandHandler handler;
  handler.Execute("echo first", std::chrono::seconds(2));
  ASSERT_EQ(CommandState::SUCCESS, WaitUntilDone(handler));
  handler.Execute("echo second", std::chrono::seconds(2));
  ASSERT_EQ(CommandState::SUCCESS, WaitUntilDone(handler));
  EXPECT_NE(std::string::npos, handler.GetOutput().find("second"));
}

TEST(TestCommandHandler, HaltAndDestroyReleaseTheChildProcess)
{
  const auto fds_before = OpenFdCount();
  for (int i = 0; i < 20; ++i) {
    auto handler = std::make_unique<CommandHandler>();
    handler->Execute(std::vector<std::string>{"sleep", "10"}, std::chrono::seconds(10));
    // Vary the moment of Halt() against the 100 ms period of the checker thread.
    std::this_thread::sleep_for(std::chrono::milliseconds(i * 11 % 120));
    handler->Halt();
    EXPECT_EQ(CommandState::FAILURE, handler->GetState());
    handler->Halt();
  }
  for (int i = 0; i < 10; ++i) {
    auto handler = std::make_unique<CommandHandler>();
    handler->Execute(std::vector<std::string>{"sleep", "10"}, std::chrono::seconds(10));
    std::this_thread::sleep_for(std::chrono::milliseconds(i * 23 % 120));
  }
  EXPECT_EQ(fds_before, OpenFdCount());
}

TEST(TestCommandHandler, TimeoutKillsTheChildProcess)
{
  const auto fds_before = OpenFdCount();
  {
    CommandHandler handler;
    handler.Execute(std::vector<std::string>{"sleep", "10"}, std::chrono::milliseconds(200));
    EXPECT_EQ(CommandState::FAILURE, WaitUntilDone(handler));
    EXPECT_EQ("Timeout exceeded", handler.GetError());
    handler.Halt();
  }
  EXPECT_EQ(fds_before, OpenFdCount());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
