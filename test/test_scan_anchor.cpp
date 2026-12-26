// Copyright 2026 Thornbots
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
#include <gtest/gtest.h>
#include <limits>
#include "sentry_localization/scan_anchor.hpp"

using sentry_localization::ScanAnchor;

namespace
{
constexpr ScanAnchor::Source kFirst{1}, kSecond{2};

nav_msgs::msg::Odometry odom(double t, double x, double y = 0.0)
{
  nav_msgs::msg::Odometry msg;
  const auto ns = static_cast<int64_t>(t * 1e9 + 0.5);
  msg.header.stamp.sec = static_cast<int32_t>(ns / 1'000'000'000);
  msg.header.stamp.nanosec = static_cast<uint32_t>(ns % 1'000'000'000);
  msg.pose.pose.position.x = x;
  msg.pose.pose.position.y = y;
  return msg;
}
}  // namespace

TEST(ScanAnchor, WithholdsScanPositionUntilNavigationCoversIt)
{
  ScanAnchor anchor;
  EXPECT_FALSE(anchor.apply(odom(10.0, 0.0), kFirst, "nav_odom", 0.1));
  anchor.add_navigation(odom(9.95, -5.0));
  EXPECT_FALSE(anchor.apply(odom(10.0, 0.0), kFirst, "nav_odom", 0.1));  // navigation is older
  anchor.add_navigation(odom(10.05, -4.8));
  const auto out = anchor.apply(odom(10.0, 0.0), kFirst, "nav_odom", 0.1);
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->pose.pose.position.x, -4.9, 1e-9);  // interpolated at the scan stamp
  EXPECT_EQ(out->header.frame_id, "nav_odom");
  EXPECT_EQ(out->header.stamp, odom(10.0, 0.0).header.stamp);
}

TEST(ScanAnchor, HoldsTheOffsetWithoutNavigation)
{
  ScanAnchor anchor;
  anchor.add_navigation(odom(10.0, -5.0, 1.0));
  ASSERT_TRUE(anchor.apply(odom(10.0, 0.1, 0.2), kFirst, "nav_odom", 0.1));
  const auto out = anchor.apply(odom(60.0, 3.1, 1.2), kFirst, "nav_odom", 0.1);  // the EKF died
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->pose.pose.position.x, -2.0, 1e-9);
  EXPECT_NEAR(out->pose.pose.position.y, 2.0, 1e-9);
}

TEST(ScanAnchor, RestartedScanOdometryContinuesWhereNavigationIs)
{
  ScanAnchor anchor;
  anchor.add_navigation(odom(10.0, -5.0));
  ASSERT_TRUE(anchor.apply(odom(10.0, 0.0), kFirst, "nav_odom", 0.1));
  // 4 m driven, of which slipping wheels saw 4.6 m. The new rf2o starts at raw /odom.
  anchor.add_navigation(odom(20.0, -1.0));
  const auto out = anchor.apply(odom(20.0, 4.6), kSecond, "nav_odom", 0.1);
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->pose.pose.position.x, -1.0, 1e-9);
}

TEST(ScanAnchor, RestartedScanOdometryIsWithheldWhileNavigationIsDown)
{
  ScanAnchor anchor;
  anchor.add_navigation(odom(10.0, -5.0));
  ASSERT_TRUE(anchor.apply(odom(10.0, 0.0), kFirst, "nav_odom", 0.1));
  EXPECT_FALSE(anchor.apply(odom(20.0, 4.6), kSecond, "nav_odom", 0.1));
  anchor.add_navigation(odom(21.0, -1.0));  // navigation is back: do not bridge the outage
  EXPECT_FALSE(anchor.apply(odom(20.9, 4.6), kSecond, "nav_odom", 0.1));
  anchor.add_navigation(odom(21.03, -1.0));
  EXPECT_TRUE(anchor.apply(odom(21.02, 4.6), kSecond, "nav_odom", 0.1));
}

TEST(ScanAnchor, SkipsTheBacklogOfAStartingScanSource)
{
  ScanAnchor anchor;
  for (int i = 0; i <= 20; ++i) {anchor.add_navigation(odom(10.0 + 0.05 * i, 0.075 * i));}
  EXPECT_FALSE(anchor.apply(odom(10.4, 0.0), kFirst, "nav_odom", 0.6));
  EXPECT_FALSE(anchor.apply(odom(10.7, 0.45), kFirst, "nav_odom", 0.3));
  const auto out = anchor.apply(odom(10.9, 0.75), kFirst, "nav_odom", 0.1);
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->pose.pose.position.x, 1.35, 1e-9);
  EXPECT_TRUE(anchor.apply(odom(10.95, 0.825), kFirst, "nav_odom", 0.6));  // known by now
}

TEST(ScanAnchor, IgnoresNonfinitePositions)
{
  ScanAnchor anchor;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  anchor.add_navigation(odom(10.0, nan));
  EXPECT_FALSE(anchor.apply(odom(10.0, 0.0), kFirst, "nav_odom", 0.1));
  anchor.add_navigation(odom(10.1, 1.0));
  EXPECT_FALSE(anchor.apply(odom(10.1, nan), kFirst, "nav_odom", 0.1));
}
