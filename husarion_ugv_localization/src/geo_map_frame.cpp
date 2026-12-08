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

#include "husarion_ugv_localization/geo_map_frame.hpp"

#include <cmath>

namespace husarion_ugv_localization
{

GeoMapFrame::GeoMapFrame(double origin_lat, double origin_lon)
: projection_(origin_lat, origin_lon, 0.0)
{
}

Point2 GeoMapFrame::ToEnu(double lat, double lon) const
{
  double x, y, z;
  projection_.Forward(lat, lon, 0.0, x, y, z);
  return Point2{x, y};
}

void GeoMapFrame::Anchor(const Point2 & map_point, double lat, double lon)
{
  const Point2 enu = ToEnu(lat, lon);
  offset_ = Point2{map_point.x - enu.x, map_point.y - enu.y};
  anchored_ = true;
}

Point2 GeoMapFrame::ToMap(double lat, double lon) const
{
  const Point2 enu = ToEnu(lat, lon);
  return Point2{enu.x + offset_.x, enu.y + offset_.y};
}

void GeoMapFrame::ToLatLon(const Point2 & map_point, double & lat, double & lon) const
{
  double alt;
  projection_.Reverse(map_point.x - offset_.x, map_point.y - offset_.y, 0.0, lat, lon, alt);
}

Point2 RotateLeverArm(const Point2 & lever_arm, double yaw)
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  return Point2{c * lever_arm.x - s * lever_arm.y, s * lever_arm.x + c * lever_arm.y};
}

}  // namespace husarion_ugv_localization
