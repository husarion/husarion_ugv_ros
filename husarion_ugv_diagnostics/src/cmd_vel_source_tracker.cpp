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

#include "husarion_ugv_diagnostics/cmd_vel_source_tracker.hpp"

#include <algorithm>
#include <iterator>
#include <limits>

namespace husarion_ugv_diagnostics
{

CmdVelSourceTracker::CmdVelSourceTracker(double window_s) : window_s_(window_s) {}

void CmdVelSourceTracker::Add(
  const std::string & topic, const std::string & publisher, double stamp, bool moving)
{
  auto & publishers = topics_[topic];
  // Every rosbridge client (each open Cockpit tab) is a new publisher; forget the ones gone silent.
  for (auto old = publishers.begin(); old != publishers.end();) {
    old = stamp - old->second.last_stamp > std::max(kForgetAfterS, window_s_)
            ? publishers.erase(old)
            : std::next(old);
  }
  auto it = publishers
              .try_emplace(publisher, Activity{stamp, -std::numeric_limits<double>::infinity()})
              .first;
  it->second.last_stamp = stamp;
  if (moving) {
    it->second.last_moving_stamp = stamp;
  }
}

std::vector<SourceConflict> CmdVelSourceTracker::Conflicts(double now) const
{
  std::vector<SourceConflict> conflicts;
  for (const auto & [topic, publishers] : topics_) {
    SourceConflict conflict{topic, {}};
    bool any_moving = false;
    for (const auto & [publisher, activity] : publishers) {
      if (now - activity.last_stamp > window_s_) {
        continue;
      }
      const bool moving = now - activity.last_moving_stamp <= window_s_;
      any_moving = any_moving || moving;
      conflict.publishers.push_back({publisher, moving});
    }
    if (conflict.publishers.size() >= 2 && any_moving) {
      conflicts.push_back(conflict);
    }
  }
  return conflicts;
}

}  // namespace husarion_ugv_diagnostics
