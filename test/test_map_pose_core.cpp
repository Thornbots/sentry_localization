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

#include <cmath>

#include "sentry_localization/map_pose_core.hpp"

using sentry_localization::compose;
using sentry_localization::Cov2;
using sentry_localization::Cov6;
using sentry_localization::Pose2D;
using sentry_localization::rotate_pose_cov;

namespace
{
// pytest.approx defaults: rel 1e-6, abs 1e-12.
void expect_approx(double actual, double expected)
{
  EXPECT_NEAR(actual, expected, std::max(1e-6 * std::fabs(expected), 1e-12));
}
}  // namespace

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

// A restarted AMCL parked where its last pose was gets that pose and covariance back, plus
// drift; one that drove on gets the same correction applied to where navigation is now.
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
  EXPECT_NEAR(parked.cov[0][0], 0.04 + 0.04, 1e-12);  // 0.2 m of drift in 4 s
  EXPECT_NEAR(parked.cov[0][1], 0.01, 1e-12);
  EXPECT_NEAR(parked.cov[1][1], 0.02 + 0.04, 1e-12);

  const auto moved = sentry_localization::resume_pose(correction, {-0.8, 1.2, 0.0}, 4.0);
  EXPECT_NEAR(moved.pose.x, -3.0 + 2.0 * std::cos(0.1), 1e-12);
  EXPECT_NEAR(moved.pose.y, 1.0 + 2.0 * std::sin(0.1), 1e-12);
  EXPECT_GT(moved.cov[1][1], parked.cov[1][1] + 0.9 * 4.0 * 0.005);  // yaw over 2 m
}

TEST(MapPoseCore, YawWraps)
{
  expect_approx(compose({0.0, 0.0, 3.0}, {0.0, 0.0, 3.0}).yaw, 6.0 - 2 * M_PI);
}

namespace
{
// x-y-yaw correlation 1.5 between x and yaw, as a row-major 6x6.
Cov6 x_yaw_fixture()
{
  Cov6 c{};
  c[0] = 4.0; c[5] = c[30] = 1.5; c[7] = 1.0; c[35] = 1.0;
  return c;
}

void expect_symmetric_psd(const Cov6 & c)
{
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) {EXPECT_NEAR(c[6 * i + j], c[6 * j + i], 1e-12);}
  }
  // LDL^T pivots of a PSD matrix are nonnegative, and a zero pivot has a zero column.
  Cov6 a = c;
  for (int k = 0; k < 6; ++k) {
    const double pivot = a[7 * k];
    ASSERT_GE(pivot, -1e-9);
    for (int i = k + 1; i < 6; ++i) {
      if (pivot <= 1e-9) {
        EXPECT_NEAR(a[6 * i + k], 0.0, 1e-9);
        continue;
      }
      for (int j = k + 1; j < 6; ++j) {a[6 * i + j] -= a[6 * i + k] * a[6 * k + j] / pivot;}
    }
  }
}

void expect_cov(const Cov6 & actual, const Cov6 & expected)
{
  for (int i = 0; i < 36; ++i) {EXPECT_NEAR(actual[i], expected[i], 1e-12) << i;}
}
}  // namespace

TEST(MapPoseCore, CovRotationQuarterTurnMovesAxesAndYawCorrelation)
{
  const Cov6 r = rotate_pose_cov(x_yaw_fixture(), M_PI / 2);
  Cov6 expected{};
  expected[0] = 1.0; expected[7] = 4.0; expected[11] = expected[31] = 1.5; expected[35] = 1.0;
  expect_cov(r, expected);
  expect_symmetric_psd(r);
}

TEST(MapPoseCore, CovRotationInverseAndIdentity)
{
  const Cov6 cov = x_yaw_fixture();
  expect_cov(rotate_pose_cov(cov, 0.0), cov);
  const Cov6 back = rotate_pose_cov(cov, -M_PI / 2);
  Cov6 expected{};
  expected[0] = 1.0; expected[7] = 4.0; expected[11] = expected[31] = -1.5; expected[35] = 1.0;
  expect_cov(back, expected);
  expect_symmetric_psd(back);
  expect_cov(rotate_pose_cov(rotate_pose_cov(cov, 0.7), -0.7), cov);
}

TEST(MapPoseCore, CovRotationKeepsAFullMatrixSymmetricAndPsd)
{
  // A A^T for a dense A has every cross term.
  Cov6 cov{};
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) {
      for (int k = 0; k < 6; ++k) {
        cov[6 * i + j] += std::sin(1.0 + i + 7 * k) * std::sin(1.0 + j + 7 * k);
      }
    }
  }
  expect_symmetric_psd(rotate_pose_cov(cov, 0.7));
  expect_cov(rotate_pose_cov(rotate_pose_cov(cov, 0.7), -0.7), cov);
}

TEST(MapPoseCore, BackendCovarianceMustBeCurrentFiniteAndPositiveSemidefinite)
{
  using sentry_localization::usable_backend_covariance;
  const Cov2 cov{{{.04, .01}, {.01, .09}}};
  EXPECT_TRUE(usable_backend_covariance(cov, .01, 1, 1.5, 1));
  EXPECT_TRUE(usable_backend_covariance(Cov2{{{-1e-12, 0}, {0, 0}}}, 0, 1, 1.5, 1));
  EXPECT_FALSE(usable_backend_covariance(Cov2{{{-.001, 0}, {0, 0}}}, 0, 1, 1.5, 1));
  EXPECT_FALSE(usable_backend_covariance(cov, .01, 1, 2.01, 1));
  EXPECT_FALSE(usable_backend_covariance(cov, .01, 2, 1.5, 1));
  EXPECT_FALSE(usable_backend_covariance(cov, NAN, 1, 1.5, 1));
  EXPECT_FALSE(usable_backend_covariance(Cov2{{{.01, .1}, {.1, .01}}}, .01, 1, 1.5, 1));
  EXPECT_FALSE(usable_backend_covariance(Cov2{{{NAN, 0}, {0, .04}}}, .01, 1, 1.5, 1));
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
  // Default mount on a head turned 0.8 rad.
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
