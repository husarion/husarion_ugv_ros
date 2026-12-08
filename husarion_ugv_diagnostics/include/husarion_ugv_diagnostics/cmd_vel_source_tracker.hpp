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

#ifndef HUSARION_UGV_DIAGNOSTICS_HUSARION_UGV_DIAGNOSTICS_CMD_VEL_SOURCE_TRACKER_HPP_
#define HUSARION_UGV_DIAGNOSTICS_HUSARION_UGV_DIAGNOSTICS_CMD_VEL_SOURCE_TRACKER_HPP_

#include <map>
#include <string>
#include <vector>

namespace husarion_ugv_diagnostics
{

struct PublisherActivity
{
  std::string publisher;
  bool moving;
};

struct SourceConflict
{
  std::string topic;
  std::vector<PublisherActivity> publishers;
};

// Remembers who published on each velocity input recently. Two publishers on one input are
// interleaved by twist_mux_controller, so a joystick sending zeros cancels a UI sending motion.
class CmdVelSourceTracker
{
public:
  explicit CmdVelSourceTracker(double window_s);

  void Add(const std::string & topic, const std::string & publisher, double stamp, bool moving);

  // Inputs with two or more publishers in the last window_s, at least one of them moving.
  // Several publishers that all send zeros do not move the robot, so they are not reported.
  std::vector<SourceConflict> Conflicts(double now) const;

private:
  static constexpr double kForgetAfterS = 60.0;

  struct Activity
  {
    double last_stamp;
    double last_moving_stamp;
  };

  double window_s_;
  std::map<std::string, std::map<std::string, Activity>> topics_;
};

}  // namespace husarion_ugv_diagnostics

#endif  // HUSARION_UGV_DIAGNOSTICS_HUSARION_UGV_DIAGNOSTICS_CMD_VEL_SOURCE_TRACKER_HPP_
