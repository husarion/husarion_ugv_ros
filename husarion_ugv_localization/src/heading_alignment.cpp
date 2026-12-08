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

#include "husarion_ugv_localization/heading_alignment.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace husarion_ugv_localization
{

double YawFromQuaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

double NormalizeAngle(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

double CorrelatedFixVariance(double fix_variance, double correlation_time_s, double fix_period_s)
{
  if (!(fix_period_s > 0.0)) {
    return fix_variance;
  }
  return fix_variance * std::max(1.0, correlation_time_s / fix_period_s);
}

Pose2 LocalToMap(const Pose2 & local, const Point2 & anchor, double rotation)
{
  const double c = std::cos(rotation);
  const double s = std::sin(rotation);
  const double dx = local.x - anchor.x;
  const double dy = local.y - anchor.y;
  return Pose2{
    anchor.x + c * dx - s * dy, anchor.y + s * dx + c * dy, NormalizeAngle(local.yaw + rotation)};
}

HeadingAligner::HeadingAligner(const AlignmentParams & params) : params_(params) {}

void HeadingAligner::AddSample(const AlignmentSample & sample)
{
  samples_.push_back(sample);
  while (!samples_.empty() && sample.stamp - samples_.front().stamp > params_.max_window_s) {
    samples_.pop_front();
  }
}

AlignmentResult HeadingAligner::Fit() const
{
  const double inf = std::numeric_limits<double>::infinity();
  AlignmentResult result{0.0, inf, inf, 0.0, false};
  const std::size_t n = samples_.size();
  if (n < 3) {
    return result;
  }

  Point2 odom_mean{0.0, 0.0};
  Point2 gps_mean{0.0, 0.0};
  for (const auto & s : samples_) {
    odom_mean.x += s.odom.x;
    odom_mean.y += s.odom.y;
    gps_mean.x += s.gps.x;
    gps_mean.y += s.gps.y;
  }
  odom_mean = {odom_mean.x / n, odom_mean.y / n};
  gps_mean = {gps_mean.x / n, gps_mean.y / n};

  // 2D Procrustes: the rotation that best maps the centred odom track onto the centred GPS track.
  double dot = 0.0;
  double cross = 0.0;
  double spread = 0.0;
  const Point2 first = samples_.front().odom;
  for (const auto & s : samples_) {
    const double ox = s.odom.x - odom_mean.x;
    const double oy = s.odom.y - odom_mean.y;
    const double gx = s.gps.x - gps_mean.x;
    const double gy = s.gps.y - gps_mean.y;
    dot += ox * gx + oy * gy;
    cross += ox * gy - oy * gx;
    spread += ox * ox + oy * oy;
    result.baseline = std::max(result.baseline, std::hypot(s.odom.x - first.x, s.odom.y - first.y));
  }
  if (spread <= 0.0) {
    return result;
  }
  result.rotation = std::atan2(cross, dot);

  const double c = std::cos(result.rotation);
  const double sn = std::sin(result.rotation);
  double sq_sum = 0.0;
  for (const auto & s : samples_) {
    const double ox = s.odom.x - odom_mean.x;
    const double oy = s.odom.y - odom_mean.y;
    const double ex = (s.gps.x - gps_mean.x) - (c * ox - sn * oy);
    const double ey = (s.gps.y - gps_mean.y) - (sn * ox + c * oy);
    sq_sum += ex * ex + ey * ey;
  }
  result.residual_rms = std::sqrt(sq_sum / n);
  // Only the cross-track residual component constrains the rotation, hence the 1/sqrt(2).
  result.rotation_stddev = (result.residual_rms / std::sqrt(2.0)) / std::sqrt(spread);
  // The fit stddev assumes independent fixes, but GPS error drifts slowly (autocorrelation still
  // 0.3-0.7 after 30 s on Lynx), so the whole track can be offset like one fix at each end.
  double gps_stddev_sum = 0.0;
  for (const auto & s : samples_) {
    gps_stddev_sum += s.gps_stddev;
  }
  if (result.baseline > 0.0) {
    result.rotation_stddev = std::max(
      result.rotation_stddev, (gps_stddev_sum / n) * std::sqrt(2.0) / result.baseline);
  }

  result.accepted = result.baseline >= params_.min_baseline_m &&
                    result.residual_rms <= params_.max_residual_m &&
                    result.rotation_stddev <= params_.max_rotation_stddev;
  return result;
}

}  // namespace husarion_ugv_localization
