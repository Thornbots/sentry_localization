// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
#include <gtest/gtest.h>
#include "sentry_localization/ekf_input.hpp"
#include "sentry_localization/navigation_offset.hpp"

TEST(EkfInput, CarriesTwistAndStampWithoutFusingTheRawPosition)
{
  nav_msgs::msg::Odometry raw;
  raw.header.stamp.sec = 12;
  raw.header.stamp.nanosec = 345;
  raw.header.frame_id = "odom";
  raw.child_frame_id = "root";
  raw.pose.pose.position.x = -3.53;
  raw.pose.pose.position.y = 1.25;
  raw.twist.twist.linear.x = 2.0;
  raw.twist.twist.linear.y = -1.0;
  raw.twist.covariance[0] = 0.0001;
  const auto input = sentry_localization::ekf_input(raw, "nav_odom");
  EXPECT_EQ(input.header.stamp, raw.header.stamp);
  EXPECT_EQ(input.header.frame_id, "nav_odom");
  EXPECT_EQ(input.child_frame_id, "root");
  EXPECT_EQ(input.twist, raw.twist);
  EXPECT_DOUBLE_EQ(input.pose.pose.position.x, 0.0);
  EXPECT_DOUBLE_EQ(input.pose.pose.position.y, 0.0);
}

TEST(EkfInput, HeadingIsDefinedInNavigationAxesWithoutAnOutputTfDependency)
{
  nav_msgs::msg::Odometry raw;
  raw.pose.pose.orientation.z = 0.2;
  raw.pose.pose.orientation.w = 0.98;
  raw.pose.covariance[35] = 0.00001;
  const auto input = sentry_localization::ekf_input(raw, "custom_navigation");
  EXPECT_EQ(input.header.frame_id, "custom_navigation");
  EXPECT_DOUBLE_EQ(input.pose.pose.orientation.x, 0.0);
  EXPECT_DOUBLE_EQ(input.pose.pose.orientation.y, 0.0);
  EXPECT_DOUBLE_EQ(input.pose.pose.orientation.z, 0.0);
  EXPECT_DOUBLE_EQ(input.pose.pose.orientation.w, 1.0);
  EXPECT_DOUBLE_EQ(input.pose.covariance[35], raw.pose.covariance[35]);
}

TEST(NavigationOffset, WaitsForValidTeamThenOffsetsBothRawAndScanPositions)
{
  for (const bool blue : {false, true}) {
    sentry_localization::NavigationOffset offset({-2.7, 0.6, 4.1, -1.2});
    nav_msgs::msg::Odometry raw;
    raw.header.stamp.sec = 12;
    raw.child_frame_id = "root";
    raw.pose.pose.orientation.w = 1.0;
    raw.twist.twist.linear.y = 0.2;
    raw.pose.covariance[0] = 0.01;
    EXPECT_FALSE(offset.apply(raw, "nav_odom"));
    offset.observe(0, blue);
    EXPECT_FALSE(offset.apply(raw, "nav_odom"));
    offset.observe(7, blue);
    auto navigation = offset.apply(raw, "nav_odom");
    ASSERT_TRUE(navigation);
    EXPECT_DOUBLE_EQ(navigation->pose.pose.position.x, blue ? 4.1 : -2.7);
    EXPECT_DOUBLE_EQ(navigation->pose.pose.position.y, (blue ? -1.2 : 0.6));
    raw.pose.pose.position.x = 0.25;
    raw.pose.pose.position.y = -0.15;
    offset.observe(7, !blue);
    navigation = offset.apply(raw, "nav_odom");
    EXPECT_DOUBLE_EQ(navigation->pose.pose.position.x, (blue ? 4.1 : -2.7) + 0.25);
    EXPECT_DOUBLE_EQ(navigation->pose.pose.position.y, (blue ? -1.2 : 0.6) - 0.15);
    EXPECT_EQ(navigation->header.stamp, raw.header.stamp);
    EXPECT_EQ(navigation->header.frame_id, "nav_odom");
    EXPECT_EQ(navigation->child_frame_id, raw.child_frame_id);
    EXPECT_EQ(navigation->twist, raw.twist);
    EXPECT_EQ(navigation->pose.covariance, raw.pose.covariance);
    EXPECT_EQ(navigation->pose.pose.orientation, raw.pose.pose.orientation);
    EXPECT_DOUBLE_EQ(raw.pose.pose.position.x, 0.25);
  }
}

TEST(NavigationOffset, RejectsNonzeroBootButAllowsTravelAfterZeroBoot)
{
  sentry_localization::NavigationOffset offset({-2.7, 0.6, 4.1, -1.2});
  offset.observe(7, true);
  nav_msgs::msg::Odometry raw;
  raw.pose.pose.position.x = 3.53;
  EXPECT_FALSE(offset.apply(raw, "nav_odom"));
  EXPECT_TRUE(offset.displaced());
  raw.pose.pose.position.x = 0.0;
  ASSERT_TRUE(offset.apply(raw, "nav_odom"));
  EXPECT_FALSE(offset.displaced());
  raw.pose.pose.position.x = 2.0;
  EXPECT_DOUBLE_EQ(offset.apply(raw, "nav_odom")->pose.pose.position.x, 6.1);
  EXPECT_FALSE(offset.displaced());
}

TEST(NavigationOffset, RoomWorkflowKeepsZeroOffsetWithoutReferee)
{
  sentry_localization::NavigationOffset offset({-2.7, 0.6, 4.1, -1.2}, false);
  nav_msgs::msg::Odometry raw;
  raw.pose.pose.position.x = 0.6;
  auto navigation = offset.apply(raw, "nav_odom");
  ASSERT_TRUE(navigation);
  EXPECT_DOUBLE_EQ(navigation->pose.pose.position.x, 0.6);
  offset.observe(7, true);
  EXPECT_DOUBLE_EQ(offset.apply(raw, "nav_odom")->pose.pose.position.x, 0.6);
}
