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

#include <sys/stat.h>
#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

#include <gtest/gtest.h>

#include "husarion_ugv_hardware_interfaces/robot_system/e_stop_reset_flags.hpp"

using husarion_ugv_hardware_interfaces::CheckEStopResetFlags;
using husarion_ugv_hardware_interfaces::kMaxEStopResetReasonLength;
using husarion_ugv_hardware_interfaces::SanitizeEStopResetReason;

class TestEStopResetFlags : public testing::Test
{
protected:
  void SetUp() override
  {
    std::string pattern = (std::filesystem::temp_directory_path() / "estop_flags_XXXXXX").string();
    ASSERT_NE(mkdtemp(pattern.data()), nullptr);
    dir_ = pattern;
  }

  void TearDown() override { std::filesystem::remove_all(dir_); }

  void Write(const std::string & name, const std::string & content)
  {
    std::ofstream file(dir_ / name, std::ios::binary);
    file << content;
  }

  std::filesystem::path dir_;
};

TEST_F(TestEStopResetFlags, EmptyDirectoryIsNoCheck)
{
  EXPECT_TRUE(CheckEStopResetFlags("", false).allowed);
  // Never reached by the hardware system, which rejects this at init, but still not a refusal.
  EXPECT_TRUE(CheckEStopResetFlags("", true).allowed);
}

TEST_F(TestEStopResetFlags, NoFilesWithoutRequireAllows)
{
  const auto decision = CheckEStopResetFlags(dir_.string(), false);
  EXPECT_TRUE(decision.allowed);
  EXPECT_EQ(decision.reason, "");
}

TEST_F(TestEStopResetFlags, MissingDirectoryWithoutRequireAllows)
{
  EXPECT_TRUE(CheckEStopResetFlags((dir_ / "missing").string(), false).allowed);
}

TEST_F(TestEStopResetFlags, PathThatIsNotADirectoryRefuses)
{
  Write("file", "");
  for (const auto & path : {dir_ / "file", dir_ / "file" / "flags"}) {
    for (const bool require : {false, true}) {
      const auto decision = CheckEStopResetFlags(path.string(), require);
      EXPECT_FALSE(decision.allowed) << path;
      EXPECT_NE(decision.reason.find("cannot check"), std::string::npos) << decision.reason;
    }
  }
}

TEST_F(TestEStopResetFlags, NoFilesWithRequireRefuses)
{
  const auto decision = CheckEStopResetFlags(dir_.string(), true);
  EXPECT_FALSE(decision.allowed);
  EXPECT_NE(decision.reason.find("refused"), std::string::npos) << decision.reason;
  EXPECT_NE(decision.reason.find((dir_ / "estop-reset-allowed").string()), std::string::npos)
    << decision.reason;
}

TEST_F(TestEStopResetFlags, MissingDirectoryWithRequireRefuses)
{
  EXPECT_FALSE(CheckEStopResetFlags((dir_ / "missing").string(), true).allowed);
}

TEST_F(TestEStopResetFlags, AllowedFileWithRequireAllows)
{
  Write("estop-reset-allowed", "");
  EXPECT_TRUE(CheckEStopResetFlags(dir_.string(), true).allowed);
}

TEST_F(TestEStopResetFlags, InhibitRefusesWithItsReason)
{
  Write("estop-reset-inhibit", "  maintenance in progress  \nsecond line\n");
  for (const bool require : {false, true}) {
    const auto decision = CheckEStopResetFlags(dir_.string(), require);
    EXPECT_FALSE(decision.allowed);
    EXPECT_EQ(decision.reason, "E-stop reset refused: maintenance in progress");
  }
}

TEST_F(TestEStopResetFlags, InhibitWinsOverAllowed)
{
  Write("estop-reset-allowed", "");
  Write("estop-reset-inhibit", "operator lock\n");
  for (const bool require : {false, true}) {
    const auto decision = CheckEStopResetFlags(dir_.string(), require);
    EXPECT_FALSE(decision.allowed);
    EXPECT_EQ(decision.reason, "E-stop reset refused: operator lock");
  }
}

TEST_F(TestEStopResetFlags, InhibitWithoutReasonGetsAGenericOne)
{
  for (const std::string content : {"", "\n", "   \t\r\n reason on line two"}) {
    Write("estop-reset-inhibit", content);
    const auto decision = CheckEStopResetFlags(dir_.string(), false);
    EXPECT_FALSE(decision.allowed);
    EXPECT_EQ(
      decision.reason,
      "E-stop reset refused: inhibited by " + (dir_ / "estop-reset-inhibit").string());
  }
}

TEST_F(TestEStopResetFlags, InhibitThatCannotBeReadStillRefuses)
{
  std::filesystem::create_directory(dir_ / "estop-reset-inhibit");
  EXPECT_FALSE(CheckEStopResetFlags(dir_.string(), false).allowed);
}

TEST_F(TestEStopResetFlags, InhibitPipeRefusesWithoutWaiting)
{
  // No writer, so a blocking open would hang here until the test times out.
  ASSERT_EQ(mkfifo((dir_ / "estop-reset-inhibit").c_str(), 0600), 0);
  const auto decision = CheckEStopResetFlags(dir_.string(), false);
  EXPECT_FALSE(decision.allowed);
  EXPECT_EQ(
    decision.reason,
    "E-stop reset refused: inhibited by " + (dir_ / "estop-reset-inhibit").string());
}

TEST_F(TestEStopResetFlags, CharacterCutByTheReadLimitIsDropped)
{
  Write("estop-reset-inhibit", "a" + std::string(1022, ' ') + "\xc5\x82\n");
  EXPECT_EQ(CheckEStopResetFlags(dir_.string(), false).reason, "E-stop reset refused: a");
}

TEST_F(TestEStopResetFlags, DanglingInhibitLinkRefuses)
{
  std::filesystem::create_symlink(dir_ / "nowhere", dir_ / "estop-reset-inhibit");
  EXPECT_FALSE(CheckEStopResetFlags(dir_.string(), false).allowed);
}

TEST_F(TestEStopResetFlags, DanglingAllowedLinkDoesNotPermit)
{
  std::filesystem::create_symlink(dir_ / "nowhere", dir_ / "estop-reset-allowed");
  EXPECT_FALSE(CheckEStopResetFlags(dir_.string(), true).allowed);
}

TEST_F(TestEStopResetFlags, FilesAreReadOnEveryCall)
{
  EXPECT_TRUE(CheckEStopResetFlags(dir_.string(), false).allowed);
  Write("estop-reset-inhibit", "locked\n");
  EXPECT_FALSE(CheckEStopResetFlags(dir_.string(), false).allowed);
  std::filesystem::remove(dir_ / "estop-reset-inhibit");
  EXPECT_TRUE(CheckEStopResetFlags(dir_.string(), false).allowed);
}

TEST_F(TestEStopResetFlags, LongReasonIsCapped)
{
  Write("estop-reset-inhibit", std::string(5000, 'x'));
  const auto decision = CheckEStopResetFlags(dir_.string(), false);
  EXPECT_FALSE(decision.allowed);
  EXPECT_EQ(
    decision.reason, "E-stop reset refused: " + std::string(kMaxEStopResetReasonLength, 'x'));
}

TEST(TestSanitizeEStopResetReason, DropsControlCharacters)
{
  EXPECT_EQ(SanitizeEStopResetReason("a\x1b[31mb\tc\rd\x7f"), "a[31mbcd");
  EXPECT_EQ(SanitizeEStopResetReason(std::string("a\0b", 3)), "ab");
}

TEST(TestSanitizeEStopResetReason, Trims)
{
  EXPECT_EQ(SanitizeEStopResetReason("   spaced out   "), "spaced out");
  EXPECT_EQ(SanitizeEStopResetReason(" \t \r "), "");
}

TEST(TestSanitizeEStopResetReason, CapsWithoutSplittingUTF8)
{
  // Two-byte characters starting at an odd offset, so the cap lands inside one.
  std::string reason = "x";
  for (int i = 0; i < 150; ++i) {
    reason += "\xc5\x82";
  }
  const auto sanitized = SanitizeEStopResetReason(reason);
  EXPECT_EQ(sanitized.size(), kMaxEStopResetReasonLength - 1);
  EXPECT_EQ(static_cast<unsigned char>(sanitized.back()), 0x82);
}

TEST(TestSanitizeEStopResetReason, DropsInvalidUTF8)
{
  EXPECT_EQ(
    SanitizeEStopResetReason("a\xb3"
                             "b"),
    "ab");
  EXPECT_EQ(SanitizeEStopResetReason("ab\xc5"), "ab");
  // Overlong, surrogate, above U+10FFFF.
  EXPECT_EQ(SanitizeEStopResetReason("a\xc0\xaf\xed\xa0\x80\xf4\x90\x80\x80z"), "az");
  const std::string valid = "\xc5\x82 \xe2\x82\xac \xf0\x9f\xa4\x96";
  EXPECT_EQ(SanitizeEStopResetReason(valid), valid);
}

TEST(TestSanitizeEStopResetReason, ShortReasonIsUnchanged)
{
  EXPECT_EQ(SanitizeEStopResetReason("battery swap, back at 14:00"), "battery swap, back at 14:00");
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
