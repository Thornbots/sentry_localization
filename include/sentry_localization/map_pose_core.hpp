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

// Planar map->root composition for map_pose_publisher (no rclcpp).
#pragma once

#include <array>

namespace sentry_localization
{

struct Pose2D
{
  double x;
  double y;
  double yaw;
};

using Cov2 = std::array<std::array<double, 2>, 2>;

// map->root from map->nav_odom and the nav_odom->root navigation pose; yaw
// wrapped to (-pi, pi].
Pose2D compose(const Pose2D & map_odom, const Pose2D & odom_root);

// map->nav_odom from backend map->root and local nav_odom->root at one stamp.
Pose2D map_correction(const Pose2D & map_root, const Pose2D & nav_root);

// A planar pose in map with its covariance; cov is [x, y, yaw].
struct PoseCov
{
  Pose2D pose;
  std::array<std::array<double, 3>, 3> cov;
};

// map->root from a backend that tracks another frame (slam_toolbox tracks the lidar),
// given root->tracked at the same stamp. The covariance gains the lever arm's yaw terms.
PoseCov root_from_tracked(const PoseCov & map_tracked, const Pose2D & root_tracked);

// Where a restarted AMCL starts: map->root now, from the last good map->nav_odom, `age_s`
// old, and today's nav_odom->root. Navigation drift since then widens the covariance.
PoseCov resume_pose(const PoseCov & map_nav, const Pose2D & nav_root, double age_s);
constexpr double kResumeMaxAge = 10.0;    // s; 0.5 m of assumed drift
constexpr double kResumeDriftRate = 0.05;  // m std-dev per second; rf2o read within 3%

// A backend covariance is usable only at/after its stamp, within its lifetime,
// and with finite nonnegative yaw variance and positive-semidefinite xy covariance.
bool usable_backend_covariance(const Cov2 & cov, double yaw_var,
  double backend_t, double pose_t, double max_age_s);

// Row-major pose covariance (x, y, z, roll, pitch, yaw).
using Cov6 = std::array<double, 36>;

// Express a pose covariance in a frame rotated by yaw: R C R^T, turning both the
// position and the rotation axes, so every cross term follows.
Cov6 rotate_pose_cov(const Cov6 & cov, double yaw);

}  // namespace sentry_localization
