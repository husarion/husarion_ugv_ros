// Copyright 2026 Husarion sp. z o.o.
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

#include "husarion_ugv_hardware_interfaces/robot_system/e_stop_reset_flags.hpp"

#include <array>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>

namespace husarion_ugv_hardware_interfaces
{

namespace
{

enum class FlagState { ABSENT, PRESENT, UNKNOWN };

FlagState CheckFlag(
  const std::filesystem::path & path, const bool follow_symlink, std::string & error)
{
  std::error_code ec;
  const auto status = follow_symlink ? std::filesystem::status(path, ec)
                                     : std::filesystem::symlink_status(path, ec);
  if (status.type() == std::filesystem::file_type::not_found) {
    return FlagState::ABSENT;
  }
  if (ec) {
    error = "cannot check " + path.string() + ": " + ec.message();
    return FlagState::UNKNOWN;
  }
  return FlagState::PRESENT;
}

std::string ReadFirstLine(const std::filesystem::path & path)
{
  // A bounded read, the file may be anything the host left there.
  std::array<char, 1024> buffer{};
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    return "";
  }
  file.read(buffer.data(), buffer.size());
  const std::string content(buffer.data(), static_cast<std::size_t>(file.gcount()));
  return content.substr(0, content.find('\n'));
}

}  // namespace

std::string SanitizeEStopResetReason(const std::string & line)
{
  std::string reason;
  for (const char c : line) {
    const auto byte = static_cast<unsigned char>(c);
    if (byte < 0x20 || byte == 0x7f) {
      continue;
    }
    reason.push_back(c);
  }

  const auto first = reason.find_first_not_of(' ');
  if (first == std::string::npos) {
    return "";
  }
  reason = reason.substr(first, reason.find_last_not_of(' ') - first + 1);

  if (reason.size() > kMaxEStopResetReasonLength) {
    auto cut = kMaxEStopResetReasonLength;
    // Back off to the start of a UTF-8 character, the message goes out as a ROS string.
    while (cut > 0 && (static_cast<unsigned char>(reason[cut]) & 0xC0) == 0x80) {
      --cut;
    }
    reason.resize(cut);
    reason = reason.substr(0, reason.find_last_not_of(' ') + 1);
  }
  return reason;
}

EStopResetDecision CheckEStopResetFlags(
  const std::string & flags_dir, const bool require_allow_file)
{
  if (flags_dir.empty()) {
    return {};
  }

  const std::filesystem::path dir(flags_dir);
  const auto inhibit_path = dir / kEStopResetInhibitFile;
  std::string error;

  // A dangling link still counts as an inhibit, the host meant to leave something there.
  switch (CheckFlag(inhibit_path, false, error)) {
    case FlagState::PRESENT: {
      auto reason = SanitizeEStopResetReason(ReadFirstLine(inhibit_path));
      if (reason.empty()) {
        reason = "inhibited by " + inhibit_path.string();
      }
      return {false, "E-stop reset refused: " + reason};
    }
    case FlagState::UNKNOWN:
      return {false, "E-stop reset refused: " + error};
    case FlagState::ABSENT:
      break;
  }

  if (!require_allow_file) {
    return {};
  }

  const auto allowed_path = dir / kEStopResetAllowedFile;
  switch (CheckFlag(allowed_path, true, error)) {
    case FlagState::PRESENT:
      return {};
    case FlagState::UNKNOWN:
      return {false, "E-stop reset refused: " + error};
    case FlagState::ABSENT:
      break;
  }
  return {false, "E-stop reset refused: no reset permission file " + allowed_path.string()};
}

}  // namespace husarion_ugv_hardware_interfaces
