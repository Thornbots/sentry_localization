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

#include <cmath>

#include "sentry_localization/map_pose_core.hpp"

using sentry_localization::compose;
using sentry_localization::Pose2D;

namespace
{
void expect_approx(double actual, double expected)
{
  EXPECT_NEAR(actual, expected, std::max(1e-6 * std::fabs(expected), 1e-12));
}
}

TEST(MapPoseCore, IdentityMapOdomPassesPoseThrough)
{
  const Pose2D p = compose({0.0, 0.0, 0.0}, {1.0, -2.0, 0.3});
  expect_approx(p.x, 1.0);
  expect_approx(p.y, -2.0);
  expect_approx(p.yaw, 0.3);
}

TEST(MapPoseCore, TranslationAdds)
{
  const Pose2D p = compose({0.5, 0.25, 0.0}, {1.0, 1.0, 0.0});
  expect_approx(p.x, 1.5);
  expect_approx(p.y, 1.25);
  expect_approx(p.yaw, 0.0);
}

TEST(MapPoseCore, RotationTurnsOdomPositionThenTranslates)
{
  const Pose2D p = compose({1.0, 0.0, M_PI / 2}, {2.0, 0.0, 0.0});
  expect_approx(p.x, 1.0);
  expect_approx(p.y, 2.0);
  expect_approx(p.yaw, M_PI / 2);
}

TEST(MapPoseCore, ResumePoseAppliesTheLastCorrectionToNavigationNow)
{
  const sentry_localization::PoseCov last{{-3.0, 1.0, 0.1},
    {{{0.04, 0.01, 0.0}, {0.01, 0.02, 0.0}, {0.0, 0.0, 0.005}}}};
  const Pose2D nav_then{-2.8, 1.2, 0.0};
  const auto correction = sentry_localization::root_from_tracked(last, nav_then);
  const auto parked = sentry_localization::resume_pose(correction, nav_then, 4.0);
  EXPECT_NEAR(parked.pose.x, -3.0, 1e-12);
  EXPECT_NEAR(parked.pose.y, 1.0, 1e-12);
  EXPECT_NEAR(parked.pose.yaw, 0.1, 1e-12);
  EXPECT_NEAR(parked.cov[0][0], 0.04 + 0.04, 1e-12);
  EXPECT_NEAR(parked.cov[0][1], 0.01, 1e-12);
  EXPECT_NEAR(parked.cov[1][1], 0.02 + 0.04, 1e-12);

  const auto moved = sentry_localization::resume_pose(correction, {-0.8, 1.2, 0.0}, 4.0);
  EXPECT_NEAR(moved.pose.x, -3.0 + 2.0 * std::cos(0.1), 1e-12);
  EXPECT_NEAR(moved.pose.y, 1.0 + 2.0 * std::sin(0.1), 1e-12);
  EXPECT_GT(moved.cov[1][1], parked.cov[1][1] + 0.9 * 4.0 * 0.005);
}

TEST(MapPoseCore, YawWraps)
{
  expect_approx(compose({0.0, 0.0, 3.0}, {0.0, 0.0, 3.0}).yaw, 6.0 - 2 * M_PI);
}

TEST(MapPoseCore, CorrectionPairsPosesAtTheSameCaptureStamp)
{
  const Pose2D nav{2, 3, .3}, map{5, -4, .7};
  const auto correction = sentry_localization::map_correction(map, nav);
  const auto recovered = compose(correction, nav);
  EXPECT_NEAR(recovered.x, map.x, 1e-9);
  EXPECT_NEAR(recovered.y, map.y, 1e-9);
  EXPECT_NEAR(recovered.yaw, map.yaw, 1e-9);
}

TEST(MapPoseCore, TrackedLidarPoseBecomesRootWithItsLeverArmCovariance)
{
  const Pose2D root{5.25, -3.0, 0.0};
  const Pose2D mount = compose({0.0, 0.0, 0.8}, {-0.105, -0.193, 0.5907});
  const Pose2D lidar = compose(root, mount);
  const double yaw_var = 0.01;
  const auto out = sentry_localization::root_from_tracked(
    {lidar, {{{0.04, 0.0, 0.0}, {0.0, 0.09, 0.0}, {0.0, 0.0, yaw_var}}}}, mount);
  expect_approx(out.pose.x, root.x);
  expect_approx(out.pose.y, root.y);
  expect_approx(out.pose.yaw, 0.0);
  const double dx = root.x - lidar.x, dy = root.y - lidar.y;
  expect_approx(out.cov[0][0], 0.04 + yaw_var * dy * dy);
  expect_approx(out.cov[1][1], 0.09 + yaw_var * dx * dx);
  expect_approx(out.cov[0][1], -yaw_var * dx * dy);
  expect_approx(out.cov[1][0], out.cov[0][1]);
  expect_approx(out.cov[0][2], -yaw_var * dy);
  expect_approx(out.cov[1][2], yaw_var * dx);
  expect_approx(out.cov[2][2], yaw_var);
}
