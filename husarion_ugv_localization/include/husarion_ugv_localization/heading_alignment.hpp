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

#ifndef HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_HEADING_ALIGNMENT_HPP_
#define HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_HEADING_ALIGNMENT_HPP_

#include <cstddef>
#include <deque>

namespace husarion_ugv_localization
{

struct Point2
{
  double x;
  double y;
};

struct Pose2
{
  double x;
  double y;
  double yaw;
};

struct AlignmentSample
{
  double stamp;
  Point2 gps;
  Point2 odom;
  // Reported horizontal standard deviation of the fix [m].
  double gps_stddev = 0.0;
};

struct AlignmentResult
{
  // Rotation that maps the odom frame onto ENU: gps ~= R(rotation) * odom + t.
  double rotation;
  double rotation_stddev;
  double residual_rms;
  double baseline;
  bool accepted;
};

struct AlignmentParams
{
  double max_residual_m;
  double max_window_s;
  double max_rotation_stddev;
  double min_baseline_m;
};

double YawFromQuaternion(double x, double y, double z, double w);

double NormalizeAngle(double angle);

// Variance to fuse a fix with when GPS error is correlated over correlation_time_s: fixes closer
// together than that are not independent, so each counts as fix_period_s / correlation_time_s of
// one independent fix.
double CorrelatedFixVariance(double fix_variance, double correlation_time_s, double fix_period_s);

// Pose in the ENU-aligned map frame for a pose in the local odom frame. The map frame is anchored
// so that the odom point `anchor` has the same coordinates in both frames.
Pose2 LocalToMap(const Pose2 & local, const Point2 & anchor, double rotation);

class HeadingAligner
{
public:
  explicit HeadingAligner(const AlignmentParams & params);

  void AddSample(const AlignmentSample & sample);
  AlignmentResult Fit() const;
  std::size_t Size() const { return samples_.size(); }
  void Reset() { samples_.clear(); }

private:
  AlignmentParams params_;
  std::deque<AlignmentSample> samples_;
};

}  // namespace husarion_ugv_localization

#endif  // HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_HEADING_ALIGNMENT_HPP_
