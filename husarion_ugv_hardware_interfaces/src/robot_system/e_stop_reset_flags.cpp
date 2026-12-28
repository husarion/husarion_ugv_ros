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

#include "husarion_ugv_hardware_interfaces/robot_system/e_stop_reset_flags.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <cstddef>
#include <filesystem>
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
  // status() reports not_found for ENOTDIR too, but a path through a file is a wrong path.
  if (status.type() == std::filesystem::file_type::not_found && ec != std::errc::not_a_directory) {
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
  // The refusal must not wait for its reason, and opening or reading a pipe can block.
  const int fd = open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    return "";
  }
  // A bounded read, the file may be anything the host left there.
  std::array<char, 1024> buffer{};
  ssize_t size = 0;
  struct stat file_stat = {};
  if (fstat(fd, &file_stat) == 0 && S_ISREG(file_stat.st_mode)) {
    size = read(fd, buffer.data(), buffer.size());
  }
  close(fd);
  if (size <= 0) {
    return "";
  }
  const std::string content(buffer.data(), static_cast<std::size_t>(size));
  return content.substr(0, content.find('\n'));
}

// Length of the valid UTF-8 character at pos, 0 when there is none.
std::size_t UTF8CharLength(const std::string & text, const std::size_t pos)
{
  const auto byte = [&text](const std::size_t i) { return static_cast<unsigned char>(text[i]); };
  const auto lead = byte(pos);
  if (lead < 0x80) {
    return 1;
  }
  const std::size_t length = lead >= 0xC2 && lead <= 0xDF   ? 2
                             : lead >= 0xE0 && lead <= 0xEF ? 3
                             : lead >= 0xF0 && lead <= 0xF4 ? 4
                                                            : 0;
  if (length == 0 || pos + length > text.size()) {
    return 0;
  }
  for (std::size_t i = pos + 1; i < pos + length; ++i) {
    if ((byte(i) & 0xC0) != 0x80) {
      return 0;
    }
  }
  // Overlong encodings, surrogates and code points above U+10FFFF.
  const auto second = byte(pos + 1);
  if (
    (lead == 0xE0 && second < 0xA0) || (lead == 0xED && second > 0x9F) ||
    (lead == 0xF0 && second < 0x90) || (lead == 0xF4 && second > 0x8F)) {
    return 0;
  }
  return length;
}

}  // namespace

std::string SanitizeEStopResetReason(const std::string & line)
{
  std::string reason;
  for (std::size_t pos = 0; pos < line.size();) {
    const auto length = UTF8CharLength(line, pos);
    const auto byte = static_cast<unsigned char>(line[pos]);
    if (length > 0 && byte >= 0x20 && byte != 0x7f) {
      reason.append(line, pos, length);
    }
    pos += length > 0 ? length : 1;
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
