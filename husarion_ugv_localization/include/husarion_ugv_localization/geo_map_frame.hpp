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

#ifndef HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_GEO_MAP_FRAME_HPP_
#define HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_GEO_MAP_FRAME_HPP_

#include <GeographicLib/LocalCartesian.hpp>

#include "husarion_ugv_localization/heading_alignment.hpp"

namespace husarion_ugv_localization
{

// The ENU-aligned map frame: a local tangent plane at the first fix, shifted so that the map pose
// set at alignment and the GPS agree.
class GeoMapFrame
{
public:
  GeoMapFrame(double origin_lat, double origin_lon);

  Point2 ToEnu(double lat, double lon) const;
  void Anchor(const Point2 & map_point, double lat, double lon);
  bool Anchored() const { return anchored_; }
  Point2 ToMap(double lat, double lon) const;
  void ToLatLon(const Point2 & map_point, double & lat, double & lon) const;

private:
  GeographicLib::LocalCartesian projection_;
  Point2 offset_{0.0, 0.0};
  bool anchored_ = false;
};

// Lever arm of the antenna, given in base_link, rotated into a frame where the robot has `yaw`.
Point2 RotateLeverArm(const Point2 & lever_arm, double yaw);

}  // namespace husarion_ugv_localization

#endif  // HUSARION_UGV_LOCALIZATION_HUSARION_UGV_LOCALIZATION_GEO_MAP_FRAME_HPP_
