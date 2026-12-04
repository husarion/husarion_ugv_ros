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

#include <cmath>

#include <gtest/gtest.h>

#include "husarion_ugv_localization/geo_map_frame.hpp"

using husarion_ugv_localization::GeoMapFrame;
using husarion_ugv_localization::Point2;
using husarion_ugv_localization::RotateLeverArm;

TEST(GeoMapFrame, EnuAxesAtOrigin)
{
  const GeoMapFrame frame(50.0, 20.0);
  const Point2 north = frame.ToEnu(50.001, 20.0);
  const Point2 east = frame.ToEnu(50.0, 20.001);
  EXPECT_NEAR(north.x, 0.0, 1e-6);
  EXPECT_NEAR(north.y, 111.2, 0.2);
  EXPECT_NEAR(east.x, 71.7, 0.2);
  EXPECT_NEAR(east.y, 0.0, 0.01);
}

TEST(GeoMapFrame, AnchorMapsTheFixToTheGivenPoint)
{
  GeoMapFrame frame(50.0, 20.0);
  EXPECT_FALSE(frame.Anchored());
  frame.Anchor(Point2{3.0, -4.0}, 50.0005, 20.0007);
  ASSERT_TRUE(frame.Anchored());
  const Point2 p = frame.ToMap(50.0005, 20.0007);
  EXPECT_NEAR(p.x, 3.0, 1e-9);
  EXPECT_NEAR(p.y, -4.0, 1e-9);
}

TEST(GeoMapFrame, RoundTripThroughLatLon)
{
  GeoMapFrame frame(50.0, 20.0);
  frame.Anchor(Point2{10.0, 20.0}, 50.0001, 20.0001);
  double lat, lon;
  frame.ToLatLon(Point2{250.0, -730.0}, lat, lon);
  const Point2 p = frame.ToMap(lat, lon);
  EXPECT_NEAR(p.x, 250.0, 1e-4);
  EXPECT_NEAR(p.y, -730.0, 1e-4);
}

TEST(GeoMapFrame, LeverArmRotatesWithYaw)
{
  const Point2 lever{0.5, 0.1};
  const Point2 r = RotateLeverArm(lever, M_PI / 2.0);
  EXPECT_NEAR(r.x, -0.1, 1e-12);
  EXPECT_NEAR(r.y, 0.5, 1e-12);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
